"""Stand-in for the SPIKE 3 motor_pair module.

Forward motion turns the left motor counterclockwise and the right motor clockwise, as on a
driving base with mirrored motors.
"""

from robotbench.spike.hub import BRAKE, PORTS, Gather, current, sync

PAIR_1, PAIR_2, PAIR_3 = 0, 1, 2


def pair(pair, left_motor, right_motor):
    current().pairs[pair] = (PORTS[left_motor], PORTS[right_motor])


def unpair(pair):
    current().pairs.pop(pair, None)


def _motors(p):
    left, right = current().pairs[p]
    return current().motor(left), current().motor(right)


def _split(steering, velocity):
    s = max(-100, min(100, steering))
    # Positive steering turns right by slowing the right wheel; negative turns left.
    left = velocity if s >= 0 else velocity * (1 + s / 50.0)
    right = velocity if s <= 0 else velocity * (1 - s / 50.0)
    return left, right


def move(pair, steering, *, velocity=360, acceleration=1000):
    lm, rm = _motors(pair)
    vl, vr = _split(steering, velocity)
    lm.run(-vl, acceleration)
    rm.run(vr, acceleration)


def move_tank(pair, left_velocity, right_velocity, *, acceleration=1000):
    lm, rm = _motors(pair)
    lm.run(-left_velocity, acceleration)
    rm.run(right_velocity, acceleration)


def _for_degrees(lm, rm, degrees, vl, vr, stop, acceleration, deceleration):
    fast = max(abs(vl), abs(vr), 1e-9)
    dl, dr = degrees * abs(vl) / fast, degrees * abs(vr) / fast
    wl = lm.run_for_degrees(-dl if vl >= 0 else dl, abs(vl), stop, acceleration, deceleration)
    wr = rm.run_for_degrees(dr if vr >= 0 else -dr, abs(vr), stop, acceleration, deceleration)
    sync(lm, rm)
    return Gather([wl, wr])


def move_for_degrees(
    pair, degrees, steering, *, velocity=360, stop=BRAKE, acceleration=1000, deceleration=1000
):
    lm, rm = _motors(pair)
    vl, vr = _split(steering, velocity)
    return _for_degrees(lm, rm, degrees, vl, vr, stop, acceleration, deceleration)


def move_tank_for_degrees(
    pair,
    degrees,
    left_velocity,
    right_velocity,
    *,
    stop=BRAKE,
    acceleration=1000,
    deceleration=1000,
):
    lm, rm = _motors(pair)
    return _for_degrees(
        lm, rm, degrees, left_velocity, right_velocity, stop, acceleration, deceleration
    )


def move_for_time(
    pair, duration, steering, *, velocity=360, stop=BRAKE, acceleration=1000, deceleration=1000
):
    lm, rm = _motors(pair)
    vl, vr = _split(steering, velocity)
    return Gather(
        [
            lm.run_for_time(duration, -vl, stop, acceleration, deceleration),
            rm.run_for_time(duration, vr, stop, acceleration, deceleration),
        ]
    )


def move_tank_for_time(
    pair,
    left_velocity,
    right_velocity,
    duration,
    *,
    stop=BRAKE,
    acceleration=1000,
    deceleration=1000,
):
    lm, rm = _motors(pair)
    return Gather(
        [
            lm.run_for_time(duration, -left_velocity, stop, acceleration, deceleration),
            rm.run_for_time(duration, right_velocity, stop, acceleration, deceleration),
        ]
    )


def stop(pair, *, stop=BRAKE):
    for m in _motors(pair):
        m.stop(stop)
