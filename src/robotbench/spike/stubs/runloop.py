"""Stand-in for the SPIKE 3 runloop module, on simulated time."""

from robotbench.spike.hub import Gather, Sleep, Until, current


def run(*coros):
    current().run(*coros, max_seconds=current().time_limit)


def sleep_ms(ms):
    return Sleep(current(), ms / 1000.0)


def until(fn, timeout=None):
    return Until(fn, current(), timeout / 1000.0 if timeout else None)


def gather(*waits):
    return Gather(list(waits))
