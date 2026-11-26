"""Stand-in for the SPIKE 3 hub module."""

from types import SimpleNamespace

from robotbench.spike.hub import Sleep, current

port = SimpleNamespace(A=0, B=1, C=2, D=3, E=4, F=5)


class _LightMatrix:
    def write(self, text, intensity=100, time_per_character=500):
        current().trace.events.append((current().time, f"light_matrix.write {text}"))
        return Sleep(current(), len(str(text)) * time_per_character / 1000.0)

    def show_image(self, image):
        current().trace.events.append((current().time, f"light_matrix.show_image {image}"))

    def set_pixel(self, x, y, intensity):
        current().light[y][x] = intensity

    def get_pixel(self, x, y):
        return current().light[y][x]

    def clear(self):
        current().light = [[0] * 5 for _ in range(5)]


class _Sound:
    def beep(self, freq=440, duration=500, volume=100, **_):
        current().trace.events.append((current().time, f"beep {freq} {duration}"))
        return Sleep(current(), duration / 1000.0)

    def stop(self):
        pass

    def volume(self, volume):
        pass


class _Button:
    LEFT, RIGHT = 1, 2

    def pressed(self, button):
        # The studio's hub panel sets hub.buttons while a button is held.
        name = {1: "left", 2: "right"}.get(button)
        return 100 if name in getattr(current(), "buttons", ()) else 0


class _Motion:
    TOP, FRONT, RIGHT, BOTTOM, BACK, LEFT = 0, 1, 2, 3, 4, 5

    def tilt_angles(self):
        return current().tilt_angles()

    def reset_yaw(self, angle):
        hub = current()
        yaw = hub.tilt_angles()[0] / 10.0
        hub.yaw_offset += yaw - angle / 10.0

    def acceleration(self, raw_unfiltered=False):
        return (0, 0, 981)

    def angular_velocity(self, raw_unfiltered=False):
        # Decidegrees per second: roll, pitch and yaw rate.
        return current().angular_velocity()

    def up_face(self):
        return self.TOP

    def stable(self):
        return True


light_matrix = _LightMatrix()
sound = _Sound()
button = _Button()
motion_sensor = _Motion()
