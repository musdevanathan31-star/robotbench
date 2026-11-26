"""Stand-in for the SPIKE 3 distance_sensor module. distance() is in mm, -1 when nothing is
in range."""

from robotbench.spike.hub import current


def distance(port):
    return current().read(port, "distance")


def clear(port):
    pass


def set_pixel(port, x, y, intensity):
    pass
