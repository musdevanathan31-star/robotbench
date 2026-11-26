"""Stand-in for the SPIKE 3 force_sensor module. force() is in decinewtons."""

from robotbench.spike.hub import current


def force(port):
    return current().read(port, "force")


def pressed(port):
    return bool(current().read(port, "pressed"))


def raw(port):
    return current().read(port, "force") * 10
