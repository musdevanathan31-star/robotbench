"""The calibration kit: the SPIKE program it writes, its simulated tests and the fit."""

import contextlib
import io
import time

import pytest

from .conftest import DATA

EXAMPLES = DATA.parent.parent / "examples"
COMPACT = EXAMPLES / "spike" / "driving-base-simple.tdl.yaml"
GEARBOX = EXAMPLES / "mechanisms" / "motor-gearbox.tdl.yaml"
pytestmark = pytest.mark.library
mujoco = pytest.importorskip("mujoco")


def test_realism_round_trips_through_a_dict():
    from robotbench.physics.world import Realism

    r = Realism(tire_mu=0.7, mesh_backlash_mm=[0.1, 0.2], tire_mu_each={"w": 0.6})
    r.gyro_bias_dps = 0.04
    d = r.to_dict()
    assert d["tire_mu"] == 0.7 and d["gyro_bias_dps"] == 0.04
    assert Realism.from_dict(d) == r
    assert Realism.from_dict({"tire_torsion": 0.004}).tire_torsion == 0.004
    with pytest.raises(KeyError):
        Realism.from_dict({"sticky": 1})


def test_program_reads_ports_and_wheels_from_the_model(ldraw):
    from robotbench.physics.calibrate import program, robot

    r = robot(COMPACT)
    assert (r.left, r.right, r.arm, r.color) == (
        ("A", "motor_left"),
        ("B", "motor_right"),
        None,
        ("C", "sensor"),
    )
    assert (r.wheel_diameter_mm, r.wheel_spacing_mm) == (56.0, 120.0)
    src = program(r)
    for line in ("LEFT = port.A", "RIGHT = port.B", "COLOR = port.C", "ARM = None"):
        assert line in src
    assert "WAIT_FOR_BUTTON = True" in src and "WHEEL_SPACING_MM = 120.0" in src
    compile(src, "calibrate.py", "exec")
    # A gearbox with one motor and no hub gets only the arm test.
    assert robot(GEARBOX).tests() == ["arm"]


def test_program_runs_in_the_runner(ldraw):
    """Every test of the program runs on the simulated compact base without errors and
    prints a value line for each value the program measures."""
    from robotbench.physics.calibrate import _printed, program
    from robotbench.spike.runner import make_hub, run_program

    src = program(
        COMPACT, wait_for_button=False, tries=1, tilt_tries=2, still_seconds=1, readings=5
    )
    hub = make_hub(COMPACT, physics=True)
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        run_program(src, hub, seconds=120)
    assert "time limit reached" not in [e for _t, e in hub.trace.events]
    printed = _printed(out.getvalue())
    assert set(printed) == {
        "spin_hub_deg",
        "top_speed_dps",
        "tilt_deg",
        "still_seconds",
        "still_yaw_deg",
        "reflection_white",
        "reflection_black",
    }
    assert len(printed["top_speed_dps"]) == 2 and len(printed["tilt_deg"]) == 2
    assert printed["reflection_white"] == {"mean": 100.0, "sd": 0.0}
    assert "# Done" in out.getvalue()


def test_program_waits_for_the_left_button(ldraw):
    from robotbench.physics.calibrate import program
    from robotbench.spike.runner import make_hub, run_program

    hub = make_hub(COMPACT, physics=True)
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        run_program(program(COMPACT), hub, seconds=2)
    assert "time limit reached" in [e for _t, e in hub.trace.events]
    assert "# Test 1: Drive 1 m" in out.getvalue() and "# Test 2" not in out.getvalue()
    assert hub.motors["A"].position == 0


def test_arm_play_grows_with_backlash_and_the_fit_finds_it(ldraw):
    """The gearbox's 40-tooth output moves 0.3 degrees between its stops with 0.1 mm of
    backlash and 0.9 degrees with 0.3 mm. A fit to the play at 0.25 mm finds 0.25 mm."""
    from robotbench.physics.calibrate import fit, robot, simulate
    from robotbench.physics.world import Realism

    r = robot(GEARBOX)
    plays = [simulate("arm", Realism(backlash_mm=b), r)["arm_play_deg"] for b in (0, 0.1, 0.3)]
    assert plays[0] < 0.15 and plays[0] < plays[1] < plays[2]
    assert plays[2] == pytest.approx(0.88, abs=0.05)
    want = simulate("arm", Realism(backlash_mm=0.25), r)["arm_play_deg"]
    got = fit(r, {"arm_play_deg": want}).realism.backlash_mm
    assert got == pytest.approx(0.25, rel=0.02)


@pytest.mark.slow
def test_fit_recovers_known_values(ldraw):
    """Results simulated with tire grip 0.7, wheel radius scale 0.985 and turning friction
    0.004 fit back to each value within 2%, in under 60 s of CPU time."""
    from robotbench.physics.calibrate import fit, robot, simulate
    from robotbench.physics.world import Realism

    r = robot(COMPACT)
    known = Realism(tire_mu=0.7, wheel_radius_scale=0.985, tire_torsion=0.004)
    measured = {}
    for test in ("tilt", "drive_slow", "drive_fast", "spin", "top_speed", "still"):
        measured.update(simulate(test, known, r, still_seconds=5))
    measured.pop("caster_share")
    t = time.process_time()
    result = fit(r, measured)
    cpu = time.process_time() - t
    got = result.realism
    assert got.tire_mu == pytest.approx(0.7, rel=0.02)
    assert got.wheel_radius_scale == pytest.approx(0.985, rel=0.02)
    assert got.tire_torsion == pytest.approx(0.004, rel=0.02)
    assert got.motor_speed_scale == pytest.approx(1.0, rel=0.02)
    assert got.gyro_bias_dps == 0.0 and got.gyro_scale == pytest.approx(1.0, abs=1e-3)
    fast = result.steps[-1]
    assert fast["step"] == "drive_fast" and abs(fast["difference_mm"]) < 2
    assert cpu < 60


def test_command_line_writes_a_program_and_a_fit(ldraw, tmp_path):
    from robotbench.physics.calibrate import main, read_results

    prog = tmp_path / "calibrate.py"
    assert main(["program", str(COMPACT), "-o", str(prog)]) == 0
    compile(prog.read_text(encoding="utf-8"), "calibrate.py", "exec")
    results = tmp_path / "results.yaml"
    results.write_text("tilt_deg: [32.0, 33.0]\nstill_seconds: 60\nstill_yaw_deg: 1.2\n")
    out = tmp_path / "realism.yaml"
    assert main(["fit", str(COMPACT), str(results), "-o", str(out)]) == 0
    report = read_results(out)
    assert report["realism"]["gyro_bias_dps"] == pytest.approx(0.02)
    assert 0.6 < report["realism"]["tire_mu"] < 0.8
    assert [s["field"] for s in report["steps"]] == ["tire_mu", "gyro_bias_dps"]
