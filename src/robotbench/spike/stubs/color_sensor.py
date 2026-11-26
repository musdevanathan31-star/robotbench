"""Stand-in for the SPIKE 3 color_sensor module."""

from robotbench.spike.hub import current


def color(port):
    return current().read(port, "color")


def reflection(port):
    return current().read(port, "reflection")


def rgbi(port):
    return current().read(port, "rgbi")
