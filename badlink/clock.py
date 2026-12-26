"""The one clock everything uses. At speed 50, one real second counts as 50 s,
for the simulated drone and for this program alike."""
import time

speed = 1.0
_real = _shown = time.monotonic()       # the moment the speed last changed


def set_speed(value):
    """Changes the speed for the whole program, so it can fly one fast test at a time."""
    global speed, _real, _shown
    _real, _shown, speed = time.monotonic(), now(), float(value)


def now():
    return _shown + (time.monotonic() - _real) * speed


def sleep(seconds):
    time.sleep(max(0.0, seconds) / speed)
