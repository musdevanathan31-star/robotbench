"""Stand-in for the SPIKE 3 motor module."""

from robotbench.spike.hub import (  # noqa: F401
    BRAKE,
    CLOCKWISE,
    COAST,
    CONTINUE,
    COUNTERCLOCKWISE,
    HOLD,
    LONGEST_PATH,
    SHORTEST_PATH,
    SMART_BRAKE,
    SMART_COAST,
    current,
)

READY, RUNNING, STALLED, CANCELED, ERROR, DISCONNECTED = 0, 1, 2, 3, 4, 5


def _m(port):
    return current().motor(port)


def run(port, velocity, *, acceleration=1000):
    _m(port).run(velocity, acceleration)


def run_for_degrees(port, degrees, velocity, *, stop=BRAKE, acceleration=1000, deceleration=1000):
    return _m(port).run_for_degrees(degrees, velocity, stop, acceleration, deceleration)


def run_for_time(port, duration, velocity, *, stop=BRAKE, acceleration=1000, deceleration=1000):
    return _m(port).run_for_time(duration, velocity, stop, acceleration, deceleration)


def run_to_relative_position(
    port, position, velocity, *, stop=BRAKE, acceleration=1000, deceleration=1000
):
    return _m(port).run_to_position(position, velocity, stop, acceleration, deceleration)


def run_to_absolute_position(
    port,
    position,
    velocity,
    *,
    direction=SHORTEST_PATH,
    stop=BRAKE,
    acceleration=1000,
    deceleration=1000,
):
    m = _m(port)
    cur = m.position + m.offset
    delta = (position - cur) % 360.0
    if direction == COUNTERCLOCKWISE:
        delta -= 360.0
    elif direction == SHORTEST_PATH:
        delta = delta - 360.0 if delta > 180 else delta
    elif direction == LONGEST_PATH:
        delta = delta - 360.0 if delta <= 180 else delta
    return m.run_to_position(m.position + delta, velocity, stop, acceleration, deceleration)


def stop(port, *, stop=BRAKE):
    _m(port).stop(stop)


def set_duty_cycle(port, pwm):
    _m(port).set_duty(pwm / 100.0)


def velocity(port):
    m = _m(port)
    return int(round(m.measured_speed if m.measured_speed is not None else m.velocity))


def relative_position(port):
    return int(round(_m(port).encoder))


def reset_relative_position(port, position):
    m = _m(port)
    m.offset += m.position - position
    m.position = float(position)


def absolute_position(port):
    return _m(port).absolute


def get_duty_cycle(port):
    m = _m(port)
    return int(round(m.velocity / m.max_speed * 10000))
