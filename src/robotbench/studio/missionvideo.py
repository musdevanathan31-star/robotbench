"""Render a saved mission run as an MP4 (``robotbench mission video``).

The video shows the run the way the Program tab replays it: the robot's parts move with the
trace's body poses (``g``), and the mission models move with ``f`` and ``fg`` from where the
field scene draws them (``studio.field.scene``). Everything is drawn with the LDraw part
meshes in pygfx, offscreen, on the mat image with the table and its walls.

The camera follows the robot from a little behind, above and to one side of it, turned
toward the mission's own models, so the robot and the model it works on fill the frame. Its path is
worked out for the whole run first and smoothed, so it doesn't jerk when the robot turns.
Plain text on the frame gives the run's name, the time, the score as it changes, and short
event lines, at sizes a phone in landscape shows clearly. The last frame is held for
``hold`` seconds with the final score.

The MP4 is H.264 in yuv420p at CRF 27 with the index at the front (``+faststart``), so a
browser starts playing it before it has all of it. A poster frame, the start of the run, is
written next to it as a JPG.

Coordinates: the scene is glTF's, in meters, with x east, y up and -z north, and the mat's
south-west corner at the origin, the same frame as the trace's matrices.
"""

from __future__ import annotations

import json
import math
import re
from collections import defaultdict
from pathlib import Path

import numpy as np

SIZE = (1280, 720)
SUPERSAMPLE = 1.5
ELEVATION = 40  # degrees above the mat the camera looks down
FOV = 55  # pygfx spreads it over the whole frame, so the height sees about 41 degrees
CRF = 27
# Where the camera keeps the robot and the mission's model, in -1 to 1 frame coordinates
# (x, then y up): below the run's panel and above the event lines.
FIT_BOX = ((-0.9, 0.9), (-0.72, 0.52))
SMOOTH_S = 0.7  # how much the camera's direction is smoothed, as a Gaussian's sigma in s
ROBOT_HALF = 0.14  # half the robot's width with an attachment, m
MIN_DIST = 0.55  # the camera never comes closer than this to its target, m
REACH = 0.5  # the model is framed once the robot is this close to it, m
SIDE_DEG = 55  # how far the camera turns from looking along the robot-to-model line
S = 0.0004  # LDU to meters
TO_GLTF = np.array([S, -S, -S], np.float32)
BACKGROUND = "#e9edf1"
FONT_NAMES = ("segoeui.ttf", "arial.ttf", "DejaVuSans.ttf")
BOLD_NAMES = ("segoeuib.ttf", "arialbd.ttf", "DejaVuSans-Bold.ttf")


def _font(size: int, bold: bool = False):
    from PIL import ImageFont

    for name in BOLD_NAMES if bold else FONT_NAMES:
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            continue
    return ImageFont.load_default(size)


def _mat4(a) -> np.ndarray:
    """A column-major 16-list as a 4x4 matrix."""
    return np.asarray(a, float).reshape(4, 4).T


# --- what to draw --------------------------------------------------------------------------


class Parts:
    """Instanced meshes for a list of instances ``{ldraw, color, base}``: one InstancedMesh
    per part, main color and face color. ``set`` moves every instance."""

    def __init__(self, catalog, colors, items: list[dict]):
        import pygfx as gfx

        self.root = gfx.Group()
        self.base = np.array([i["base"] for i in items]).reshape(-1, 4, 4)
        self.objects: list[tuple[object, np.ndarray]] = []  # (InstancedMesh, item indexes)
        groups: dict[tuple[str, int], list[int]] = defaultdict(list)
        for k, i in enumerate(items):
            groups[(i["ldraw"], i["color"])].append(k)
        materials: dict = {}
        for (ldraw, main), idx in groups.items():
            try:
                pm = catalog.meshes.get(ldraw)
            except Exception:  # a part without a mesh
                continue
            if pm is None or not len(pm.positions):
                continue
            pos = (pm.positions * TO_GLTF).astype(np.float32)
            nrm = (pm.normals * np.array([1, -1, -1], np.float32)).astype(np.float32)
            ids = np.array(idx)
            for code, start, count, two in pm.groups:
                tri = pm.indices[start : start + count]
                used, local = np.unique(tri, return_inverse=True)
                geo = gfx.Geometry(
                    positions=pos[used],
                    normals=nrm[used],
                    indices=local.reshape(-1, 3).astype(np.uint32),
                )
                rgba = colors.resolve(code, main)
                key = (tuple(round(c, 3) for c in rgba), bool(two))
                mat = materials.get(key)
                if mat is None:
                    transparent = rgba[3] < 0.999
                    mat = gfx.MeshPhongMaterial(
                        color=rgba,
                        shininess=22,
                        specular="#2a2a2a",
                        side="both" if two or transparent else "front",
                        alpha_mode="blend" if transparent else "solid",
                    )
                    materials[key] = mat
                obj = gfx.InstancedMesh(geo, mat, len(ids))
                self.root.add(obj)
                self.objects.append((obj, ids))

    def set(self, world: np.ndarray) -> None:
        """Place every instance with its (N, 4, 4) world matrix."""
        for obj, ids in self.objects:
            obj.instance_buffer.data["matrix"] = world[ids].transpose(0, 2, 1).astype(np.float32)
            obj.instance_buffer.update_full()


class Edges:
    """The parts' LDraw edge lines (type 2) as one line object, moved with the parts. Only
    the instances that moved since the last frame are worked out again."""

    def __init__(self, catalog, colors, items: list[dict], thickness=0.9):
        import pygfx as gfx

        by_part: dict[str, list[int]] = defaultdict(list)
        for k, i in enumerate(items):
            by_part[i["ldraw"]].append(k)
        self.chunks: list[tuple[np.ndarray, np.ndarray]] = []  # (local points, item indexes)
        cols, owners = [], []
        for ldraw, idx in by_part.items():
            try:
                pm = catalog.meshes.get(ldraw)
            except Exception:
                continue
            if pm is None or not len(pm.edges):
                continue
            pts = pm.edges.reshape(-1, 3).astype(np.float64) * TO_GLTF
            ids = np.array(idx)
            self.chunks.append((pts, ids))
            for k in ids:
                col = colors.get(items[k]["color"])
                # Halfway between the edge color and the face color, so a far part is
                # outlined without turning dark.
                c = 0.5 * np.array(col.edge[:3]) + 0.5 * np.array(col.rgba[:3])
                cols.append(np.tile([*c, 1.0], (len(pts), 1)))
                owners.append(np.full(len(pts), k))
        self.empty = not self.chunks
        if self.empty:
            self.root = gfx.Group()
            return
        self.owner = np.concatenate(owners)
        colors_arr = np.concatenate(cols).astype(np.float32)
        self.positions = np.zeros((len(self.owner), 3), np.float32)
        self.geo = gfx.Geometry(positions=self.positions, colors=colors_arr)
        mat = gfx.LineSegmentMaterial(thickness=thickness, color_mode="vertex", aa=True)
        self.root = gfx.Line(self.geo, mat)
        self._last: np.ndarray | None = None
        self.starts = np.cumsum([0] + [len(p) * len(i) for p, i in self.chunks])[:-1]

    def set(self, world: np.ndarray, cam_eye: np.ndarray) -> None:
        """Move the lines of the instances whose matrix changed since the last call."""
        if self.empty:
            return
        if self._last is None:
            changed = np.ones(len(world), bool)
        else:
            changed = np.abs(world - self._last).reshape(len(world), -1).max(axis=1) > 1e-7
        if not changed.any():
            return
        self._last = world.copy()
        for (pts, ids), start in zip(self.chunks, self.starts, strict=True):
            n = len(pts)
            sel = np.flatnonzero(changed[ids])
            if not len(sel):
                continue
            w = world[ids[sel]]  # (k, 4, 4)
            p = np.matmul(pts[None], w[:, :3, :3].transpose(0, 2, 1)) + w[:, None, :3, 3]
            # Lines move 1 mm toward the camera, so they draw over their faces.
            to_eye = cam_eye - w[:, :3, 3]
            to_eye /= np.maximum(np.linalg.norm(to_eye, axis=1, keepdims=True), 1e-9)
            p += 0.001 * to_eye[:, None, :]
            rows = (start + sel[:, None] * n + np.arange(n)).ravel()
            self.positions[rows] = p.reshape(-1, 3)
        self.geo.positions.data[:] = self.positions
        self.geo.positions.update_full()


def _key_part(key: str) -> tuple[str, int] | None:
    from robotbench.studio.meshes import parse_key

    return parse_key(key) if key else None


def _table(info, gfx):
    """The board, the four walls and the mat image, in scene coordinates."""
    from PIL import Image

    g = gfx.Group()
    mm = 0.001
    x0, y0, x1, y1 = info.walls_mm
    wt, wh = info.wall_thickness_mm, info.wall_height_mm
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2

    def box(w, h, d, color, x, y, z):
        m = gfx.Mesh(gfx.box_geometry(w, h, d), gfx.MeshPhongMaterial(color=color, shininess=4))
        m.local.position = (x, z, -y)
        g.add(m)

    sw, sh = x1 - x0 + 2 * wt, y1 - y0 + 2 * wt
    box(sw * mm, 0.019, sh * mm, "#d9c9a8", cx * mm, cy * mm, -0.0101)
    wood = "#b88a55"
    box(sw * mm, wh * mm, wt * mm, wood, cx * mm, (y0 - wt / 2) * mm, wh / 2 * mm)
    box(sw * mm, wh * mm, wt * mm, wood, cx * mm, (y1 + wt / 2) * mm, wh / 2 * mm)
    box(wt * mm, wh * mm, (y1 - y0) * mm, wood, (x0 - wt / 2) * mm, cy * mm, wh / 2 * mm)
    box(wt * mm, wh * mm, (y1 - y0) * mm, wood, (x1 + wt / 2) * mm, cy * mm, wh / 2 * mm)
    mw, mh = info.mat_size_mm
    if info.mat_image is not None and Path(info.mat_image).exists():
        img = Image.open(info.mat_image).convert("RGBA")
        img.thumbnail((4096, 4096))
        tex = gfx.Texture(np.asarray(img), dim=2)
        mat = gfx.MeshBasicMaterial(map=tex)
    else:
        mat = gfx.MeshBasicMaterial(color="#f2f2ee")
    plane = gfx.Mesh(gfx.plane_geometry(mw * mm, mh * mm), mat)
    plane.local.rotation = _quat_x(-math.pi / 2)
    plane.local.position = (mw / 2 * mm, 0.0, -mh / 2 * mm)
    g.add(plane)
    return g


def _quat_x(a: float) -> tuple[float, float, float, float]:
    return (math.sin(a / 2), 0.0, 0.0, math.cos(a / 2))


# --- the run --------------------------------------------------------------------------------


def _read_run(folder: Path) -> tuple[dict, list[dict], dict, dict]:
    from robotbench.studio import live

    started, frames, done = live.replay(folder)
    res_path = folder / "result.json"
    result = json.loads(res_path.read_text(encoding="utf-8")) if res_path.exists() else {}
    return started, frames, done, result


def _field_items(scene: dict, run_field: dict | None) -> tuple[list[dict], np.ndarray, np.ndarray]:
    """The field scene's instances with their model index and field group, the way the
    page's ``fv.setRun`` maps them (data/web/field.js)."""
    by_name = {m["model"]: (k, m) for k, m in enumerate((run_field or {}).get("models") or [])}
    items, owner, fgroup = [], [], []
    for inst in scene["instances"]:
        spec = _key_part(inst["mesh"])
        if spec is None:
            continue
        hit = by_name.get(inst["model"])
        bid = inst["id"][len(inst["model"]) + 1 :]
        if hit is None:
            owner.append(-1)
            fgroup.append(-1)
        else:
            k, m = hit
            owner.append(k)
            fgroup.append(int(m["parts"].get(bid, m["main"])))
        items.append(
            {"ldraw": spec[0], "color": spec[1], "base": _mat4(inst["m"]), "model": inst["model"]}
        )
    return items, np.array(owner, int), np.array(fgroup, int)


def _field_world(frame: dict, base: np.ndarray, owner: np.ndarray, fgroup: np.ndarray):
    """World matrices of the field instances in a frame: ``fg[group] or f[model]`` times
    the drawn matrix, as field.js applies them."""
    n = len(base)
    t = np.broadcast_to(np.eye(4), (n, 4, 4)).copy()
    for k, a in (frame.get("f") or {}).items():
        t[owner == int(k)] = _mat4(a)
    for g, a in (frame.get("fg") or {}).items():
        t[fgroup == int(g)] = _mat4(a)
    return t @ base


def _robot_world(frame: dict, base: np.ndarray, groups: np.ndarray) -> np.ndarray:
    g = np.array(frame["g"], float).reshape(-1, 4, 4).transpose(0, 2, 1)
    return g[groups] @ base


def _robot_xy(frame: dict) -> tuple[float, float]:
    g = frame["g"][0]
    return g[12] * 1000.0, -g[14] * 1000.0


# --- text on the frames ---------------------------------------------------------------------


def _event_lines(
    frames: list[dict], timeline: list, names: dict[str, str], done_events: list | None = None
) -> list[tuple[float, str]]:
    """Short lines with their times: the score box's event lines from the frames, and a line
    each time a mission's points change in the score over time."""
    out: list[tuple[float, str]] = []
    for t, text in done_events or []:
        out.append((float(t), str(text)))
    if not done_events:
        for f in frames:
            for t, text in f.get("ev") or []:
                out.append((float(t), str(text)))
    prev: dict[str, int] = {}
    prev_passed: set[str] = set()
    for k, s in enumerate(timeline):
        t, missions = float(s[0]), s[2] or {}
        passed = set(s[3]) if len(s) > 3 else set()
        zeroed = s[4] if len(s) > 4 else {}
        if k == 0:
            prev, prev_passed = dict(missions), passed
            continue
        for mid in sorted(set(missions) | set(prev)):
            a, b = prev.get(mid, 0), missions.get(mid, 0)
            if a == b:
                continue
            gained = sorted(p for p in passed - prev_passed if p.startswith(mid + " "))
            lost = sorted(p for p in prev_passed - passed if p.startswith(mid + " "))
            if b > a and gained:
                out.append((t, f"{_lower_after_id(gained[0])} at {t:.1f} s, +{b - a} points"))
            elif b > a:
                out.append((t, f"{mid} back to {b} points at {t:.1f} s"))
            elif "touches your equipment" in str(zeroed.get(mid, "")):
                out.append((t, f"{mid} scores 0 at {t:.1f} s: the robot touches the model"))
            elif lost:
                what = _lower_after_id(lost[0])[len(mid) + 1 :]
                out.append((t, f"{mid} lost {a - b} points at {t:.1f} s: {what} stopped"))
            else:
                out.append((t, f"{mid} lost {a - b} points at {t:.1f} s"))
        prev, prev_passed = dict(missions), passed
    out.sort(key=lambda e: e[0])
    return out


def _lower_after_id(text: str) -> str:
    m = re.match(r"(M\d\d )(.)(.*)", text)
    return f"{m.group(1)}{m.group(2).lower()}{m.group(3)}" if m else text


def _score_at(timeline: list, t: float) -> tuple[int | None, dict]:
    cur = (None, {})
    for s in timeline:
        if s[0] <= t + 1e-6:
            cur = (s[1], s[2] or {})
        else:
            break
    return cur


class Overlay:
    def __init__(self, result: dict, started: dict, done: dict, frames: list[dict]):
        m = result.get("mission") or {}
        self.mission = m
        self.mid = m.get("id")
        self.title = m.get("position") or started.get("program") or "Run"
        self.mission_name = m.get("name") or ""
        self.full = m.get("full_points")
        names = {}
        for it in (result.get("score") or done.get("score") or {}).get("list") or []:
            names[it["id"]] = it["name"]
        self.names = names
        self.timeline = m.get("score_timeline") or []
        self.final = result.get("score") or done.get("score") or {}
        self.events = _event_lines(frames, self.timeline, names, done.get("events"))
        self.f_title = _font(34, bold=True)
        self.f_big = _font(30, bold=True)
        self.f_text = _font(24)

    def _panel(self, d, box, alpha=215):
        d.rounded_rectangle(
            box, radius=10, fill=(255, 255, 255, alpha), outline=(200, 205, 212, 255)
        )

    def draw(self, img, t: float, end_t: float, final: bool = False):
        from PIL import Image, ImageDraw

        layer = Image.new("RGBA", img.size, (0, 0, 0, 0))
        d = ImageDraw.Draw(layer)
        dark = (25, 30, 38, 255)
        gray = (80, 88, 98, 255)
        # Top left: the run and the time.
        head = f"{self.mid} {self.mission_name}" if self.mid and self.mission_name else self.title
        sub = f"Run: {self.title}"
        # The time and the score on the third line.
        total, missions = _score_at(self.timeline, t)
        if final:
            total = self.final.get("total", total)
            missions = {k: v for k, v in (self.final.get("missions") or {}).items() if v}
        mine = missions.get(self.mid, 0) if self.mid else None
        parts = [f"Time {min(t, end_t):.1f} s"]
        if total is not None:
            parts.append(f"Score {total}")
        if mine is not None and self.full is not None:
            parts.append(f"{self.mid}: {mine} of {self.full} points")
        line = "     ".join(parts)
        w = max(
            d.textlength(head, font=self.f_title),
            d.textlength(sub, font=self.f_text),
            d.textlength(line, font=self.f_big),
        )
        self._panel(d, (16, 16, 48 + w, 152))
        d.text((32, 18), head, font=self.f_title, fill=dark)
        d.text((32, 64), sub, font=self.f_text, fill=gray)
        d.text((32, 100), line, font=self.f_big, fill=dark)
        # Bottom left: the last few event lines up to now.
        shown = [s for et, s in self.events if et <= t + 1e-6][-3:]
        if shown and not final:
            h = 16 + 34 * len(shown)
            ew = max(d.textlength(s, font=self.f_text) for s in shown) + 32
            y0 = SIZE[1] - 16 - h
            self._panel(d, (16, y0, 16 + ew, SIZE[1] - 16))
            for k, s in enumerate(shown):
                d.text((32, y0 + 8 + 34 * k), s, font=self.f_text, fill=dark)
        if final:
            self._final_card(d)
        return Image.alpha_composite(img.convert("RGBA"), layer)

    def _final_card(self, d):
        dark = (25, 30, 38, 255)
        rows = [f"Final score {self.final.get('total', 0)}"]
        if self.mid:
            got = (self.final.get("missions") or {}).get(self.mid, 0)
            rows.append(f"{self.mid} {self.mission_name}: {got} of {self.full} points")
        others = [
            f"{k} {self.names.get(k, '')}: {v} points"
            for k, v in (self.final.get("missions") or {}).items()
            if v and k != self.mid
        ]
        rows += others
        home = self.final.get("in_home")
        if home is not None:
            rows.append("The robot ended in home." if home else "The robot did not end in home.")
        fonts = [self.f_title] + [self.f_text] * (len(rows) - 1)
        w = max(d.textlength(r, font=f) for r, f in zip(rows, fonts, strict=True)) + 60
        h = 50 + 38 * len(rows) + 10
        x0, y0 = SIZE[0] - w - 16, 16
        self._panel(d, (x0, y0, x0 + w, y0 + h), alpha=240)
        y = y0 + 20
        for r, f in zip(rows, fonts, strict=True):
            d.text((x0 + 30, y), r, font=f, fill=dark)
            y += 50 if f is self.f_title else 38


# --- the video ------------------------------------------------------------------------------


_CORNERS = np.array([[x, y, z] for x in (0, 1) for y in (0, 1) for z in (0, 1)], float)


def _mission_points(catalog, field_items: list[dict], models: list[str]) -> np.ndarray:
    """The corners of every part of the mission's models, in scene coordinates."""
    pts = []
    for it in field_items:
        if it["model"] not in models:
            continue
        try:
            b = catalog.meshes.get(it["ldraw"]).bbox
        except Exception:
            continue
        local = (b[0] + _CORNERS * (b[1] - b[0])) * TO_GLTF
        pts.append(local @ it["base"][:3, :3].T + it["base"][:3, 3])
    return np.concatenate(pts) if pts else np.zeros((0, 3))


def _gauss(values: np.ndarray, sigma: float) -> np.ndarray:
    """Smooth each column of ``values`` with a Gaussian of ``sigma`` samples, the same both
    ways in time, so the camera neither lags nor jerks."""
    if sigma <= 0 or len(values) < 3:
        return values.copy()
    from scipy.ndimage import gaussian_filter1d

    return gaussian_filter1d(values, sigma, axis=0, mode="nearest")


def _project(points, eye, target):
    """Frame coordinates (-1 to 1, y up) of points seen from ``eye`` looking at ``target``."""
    f = target - eye
    f = f / np.linalg.norm(f)
    r = np.cross(f, (0.0, 1.0, 0.0))
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    rel = points - eye
    z = np.maximum(rel @ f, 1e-6)
    tx, ty = _half_tan()
    return np.stack([(rel @ r) / (z * tx), (rel @ u) / (z * ty)], axis=1)


_HALF_TAN: tuple[float, float] | None = None


def _half_tan() -> tuple[float, float]:
    """The tangents of half the view's width and height, measured on a pygfx camera with
    ``FOV`` at ``SIZE``, because pygfx doesn't apply ``FOV`` to the height alone."""
    global _HALF_TAN
    if _HALF_TAN is None:
        import pygfx as gfx

        cam = gfx.PerspectiveCamera(FOV, SIZE[0] / SIZE[1])
        cam.set_view_size(*SIZE)
        cam.world.reference_up = (0, 1, 0)
        cam.local.position = (0.0, 0.0, 1.0)
        cam.look_at((0.0, 0.0, 0.0))
        c = np.array([0.1, 0.1, 0.0, 1.0]) @ np.asarray(cam.camera_matrix, float).T
        nx, ny = c[0] / c[3], c[1] / c[3]
        _HALF_TAN = (0.1 / nx, 0.1 / ny)  # the point is 1 m from the camera
    return _HALF_TAN


def _fits(points, eye, target) -> bool:
    p = _project(points, eye, target)
    (x0, x1), (y0, y1) = FIT_BOX
    return bool(
        (p[:, 0] >= x0).all()
        and (p[:, 0] <= x1).all()
        and (p[:, 1] >= y0).all()
        and (p[:, 1] <= y1).all()
    )


def _eye(target, back, dist):
    """The camera ``dist`` from ``target``, behind it along ``back`` and ``ELEVATION`` up."""
    e = math.radians(ELEVATION)
    return target + back * dist * math.cos(e) + np.array([0.0, dist * math.sin(e), 0.0])


def camera_path(centers: np.ndarray, model_pts: np.ndarray, fps: int) -> tuple:
    """The camera's eye and target for each video frame. ``centers`` is the robot's middle
    on the mat for each frame, ``model_pts`` the corners of the mission's models.

    The camera stands behind the robot and to one side of the line from the robot to the
    model, ``SIDE_DEG`` off it, and comes as close as it can while the robot and the model
    stay in ``FIT_BOX``. Until the robot is within ``REACH`` of the model it frames the robot
    and the mat ahead of it instead. With no model it follows the robot's drive. The
    direction, the target and the distance are smoothed over the run."""
    n = len(centers)
    have_model = len(model_pts) > 0
    m_mid = (model_pts.min(0) + model_pts.max(0)) / 2 if have_model else None
    if have_model:
        m_mid[1] = 0.0
    # The robot's drive direction, for the frames where the model gives none.
    vel = np.gradient(centers, axis=0) if n > 1 else np.zeros_like(centers)
    vel = _gauss(vel, 0.5 * fps)
    fwd = np.zeros_like(centers)
    last = np.array([0.0, 0.0, -1.0])  # north
    for i in range(n):
        v = vel[i] * [1, 0, 1]
        if np.linalg.norm(v) > 1e-5:
            last = v / np.linalg.norm(v)
        fwd[i] = last
    look = np.zeros_like(centers)
    for i in range(n):
        to_model = (m_mid - centers[i]) * [1, 0, 1] if have_model else np.zeros(3)
        d = float(np.linalg.norm(to_model))
        if have_model and d > 0.2:
            look[i] = to_model / d
        elif have_model:
            # On top of the model: blend toward the drive direction.
            w = d / 0.2
            v = w * to_model / max(d, 1e-9) + (1 - w) * fwd[i]
            look[i] = v / max(np.linalg.norm(v), 1e-9)
        else:
            look[i] = fwd[i]
    look = _gauss(look, SMOOTH_S * fps)
    look /= np.maximum(np.linalg.norm(look, axis=1, keepdims=True), 1e-9)
    # The camera looks across the line from the robot to the model at SIDE_DEG, so that
    # line runs along the frame's width. It stays on one side for the whole run: the side
    # where the camera is nearer the middle of the table.
    a = math.radians(SIDE_DEG)
    toward = look.copy()

    def turn(v, sign):
        c, s_ = math.cos(sign * a), math.sin(sign * a)
        return np.stack([c * v[:, 0] + s_ * v[:, 2], v[:, 1], -s_ * v[:, 0] + c * v[:, 2]], 1)

    mid_table = np.array([1.0, 0.0, -0.57])
    scores = []
    for sign in (1, -1):
        v = turn(look, sign)
        scores.append(np.linalg.norm(centers - v * 1.0 - mid_table, axis=1).mean())
    look = turn(look, 1 if scores[0] <= scores[1] else -1)
    box = np.array([[x, y, z] for x in (-1, 1) for y in (0.0, 1.0) for z in (-1, 1)], float)
    box *= [ROBOT_HALF, 0.2, ROBOT_HALF]
    targets = np.zeros_like(centers)
    dists = np.zeros(n)
    for i in range(n):
        c = centers[i] * [1, 0, 1]
        pts = c + box
        if have_model:
            # The model is framed once the robot is within REACH of it. Before that the
            # frame shows the robot and the mat REACH ahead of it toward the model.
            near = model_pts
            if np.linalg.norm((model_pts - c) * [1, 0, 1], axis=1).min() > REACH:
                near = c + toward[i] * REACH + box * [1, 0.5, 1]
            pts = np.concatenate([pts, near])
        # Try targets along the view between the nearest and farthest points, centered
        # across it, and keep the one that lets the camera come closest.
        side = np.cross(look[i], (0.0, 1.0, 0.0))
        along, across = (pts - c) @ look[i], (pts - c) @ side
        base = c + side * (across.min() + across.max()) / 2 + [0.0, 0.06, 0.0]
        best = (np.inf, base)
        for s_ in np.linspace(along.min(), along.max(), 9):
            t = base + look[i] * s_
            lo, hi = MIN_DIST, min(6.0, best[0])
            if not _fits(pts, _eye(t, -look[i], hi), t):
                continue
            for _ in range(24):
                mid = (lo + hi) / 2
                if _fits(pts, _eye(t, -look[i], mid), t):
                    hi = mid
                else:
                    lo = mid
            if hi < best[0]:
                best = (hi, t)
        dists[i] = best[0] if np.isfinite(best[0]) else 6.0
        targets[i] = best[1]
    targets = _gauss(targets, 0.5 * fps)
    # Smooth the distance, but never closer than a frame needs around its time.
    win = max(1, int(0.4 * fps))
    near_d = np.array([dists[max(0, i - win) : i + win + 1].max() for i in range(n)])
    dists = _gauss(near_d[:, None], 0.4 * fps)[:, 0]
    eyes = np.array([_eye(targets[i], -look[i], dists[i]) for i in range(n)])
    return eyes, targets


def _lights(scene, cam, gfx):
    scene.add(gfx.AmbientLight(intensity=0.7))
    key = gfx.DirectionalLight(intensity=2.0)
    key.local.position = (-0.6, 1.0, 0.8)
    cam.add(key)
    fill = gfx.DirectionalLight(intensity=0.6)
    fill.local.position = (0.8, -0.2, 0.5)
    cam.add(fill)
    scene.add(cam)


def make_video(
    run_folder: str | Path,
    out: str | Path | None = None,
    seconds: float | None = None,
    fps: int = 30,
    hold: float = 2.0,
    catalog=None,
) -> Path:
    """Render the run in ``run_folder`` (``trace.json`` and ``result.json``) as an MP4 at
    1280 x 720. ``seconds`` renders only the start of the run."""
    import imageio_ffmpeg
    import pygfx as gfx
    from PIL import Image
    from rendercanvas.offscreen import RenderCanvas

    from robotbench.ldraw.colors import ColorTable
    from robotbench.studio import field

    folder = Path(run_folder)
    out = Path(out) if out is not None else folder / "run.mp4"
    started, frames, done, result = _read_run(folder)
    if not frames:
        raise ValueError(f"The run in {folder} has no frames.")
    m = result.get("mission") or {}
    env = m.get("environment_folder")
    if not env:
        raise ValueError(
            "result.json has no environment folder. Run it with robotbench mission run."
        )
    docks = m.get("docks")
    if catalog is None:
        from robotbench.parts.catalog import default_catalog

        catalog = default_catalog()
    colors = ColorTable(catalog.library.ldconfig)
    info = field.read_field(env, docks)
    fscene = field.scene(env, None, docks=docks)

    # The robot: one item per instance, moved by its rigid body's pose.
    r_items, r_groups = [], []
    for inst in started.get("instances") or []:
        spec = _key_part(inst.get("mesh", ""))
        if spec is None:
            continue
        r_items.append({"ldraw": spec[0], "color": spec[1], "base": _mat4(inst["m"])})
        r_groups.append(int(inst.get("group", 0)))
    r_groups = np.array(r_groups, int)
    f_items, f_owner, f_group = _field_items(fscene, started.get("field"))

    scene = gfx.Scene()
    scene.add(gfx.Background.from_color(BACKGROUND))
    scene.add(_table(info, gfx))
    robot = Parts(catalog, colors, r_items)
    models = Parts(catalog, colors, f_items)
    scene.add(robot.root)
    scene.add(models.root)

    end_t = float(frames[-1]["t"])
    if seconds is not None:
        frames = [f for f in frames if f["t"] <= seconds + 1e-9] or frames[:1]
        end_t = float(frames[-1]["t"])
    mission_models = []
    if m.get("mission_models"):
        mission_models = list(m["mission_models"])
    mission_pts = _mission_points(catalog, f_items, mission_models)
    if len(mission_pts):
        # The model's outline on the mat and its height, capped so a tall tree still
        # leaves room for the robot.
        lo, hi = mission_pts.min(0), mission_pts.max(0)
        hi[1] = min(hi[1], 0.25)
        mission_pts = np.array(
            [[x, y, z] for x in (lo[0], hi[0]) for y in (0.0, hi[1]) for z in (lo[2], hi[2])]
        )

    # The video's frames: the trace frame on screen at each video time.
    times = [f["t"] for f in frames]
    n_video = int(math.floor(end_t * fps + 1e-6)) + 1
    picks, k = [], 0
    for i in range(n_video):
        while k + 1 < len(frames) and times[k + 1] <= i / fps + 1e-6:
            k += 1
        picks.append(k)
    centers = np.array(
        [_robot_world(frames[k], robot.base, r_groups)[:, :3, 3].mean(0) for k in picks]
    )
    eyes, targets = camera_path(centers, mission_pts, fps)

    cam = gfx.PerspectiveCamera(FOV, SIZE[0] / SIZE[1])
    cam.set_view_size(*SIZE)
    cam.world.reference_up = (0, 1, 0)
    _lights(scene, cam, gfx)
    # Edge lines, moved for the instances that move.
    robot_edges = Edges(catalog, colors, r_items)
    model_edges = Edges(catalog, colors, f_items)
    scene.add(robot_edges.root)
    scene.add(model_edges.root)

    canvas = RenderCanvas(size=SIZE, pixel_ratio=1)
    renderer = gfx.renderers.WgpuRenderer(canvas, pixel_ratio=SUPERSAMPLE)
    overlay = Overlay(result, started, done, frames)

    def render(frame: dict, eye, target) -> Image.Image:
        rw = _robot_world(frame, robot.base, r_groups)
        fw = _field_world(frame, models.base, f_owner, f_group)
        robot.set(rw)
        models.set(fw)
        robot_edges.set(rw, eye)
        model_edges.set(fw, eye)
        cam.local.position = eye
        cam.look_at(target)
        dist = float(np.linalg.norm(eye - target))
        cam.depth_range = (max(0.02, dist * 0.05), dist * 4 + 4)
        canvas.request_draw(lambda: renderer.render(scene, cam))
        return Image.fromarray(np.asarray(canvas.draw())[..., :3])

    def compose(main, t, final=False):
        return np.asarray(overlay.draw(main, t, end_t, final=final).convert("RGB"))

    out.parent.mkdir(parents=True, exist_ok=True)
    writer = imageio_ffmpeg.write_frames(
        str(out),
        SIZE,
        fps=fps,
        codec="libx264",
        pix_fmt_in="rgb24",
        pix_fmt_out="yuv420p",
        quality=None,
        macro_block_size=8,
        output_params=["-crf", str(CRF), "-preset", "medium", "-movflags", "+faststart"],
    )
    writer.send(None)
    main = None
    for i, k in enumerate(picks):
        main = render(frames[k], eyes[i], targets[i])
        img = compose(main, i / fps)
        if i == 0:
            Image.fromarray(img).save(poster_path(out), quality=88)
        writer.send(img)
    final = compose(main, end_t, final=True)
    for _ in range(int(round(hold * fps))):
        writer.send(final)
    writer.close()
    return out


def poster_path(video: Path) -> Path:
    """The poster frame next to a video: ``m01-push-bar.jpg`` for ``m01-push-bar.mp4``."""
    return Path(video).with_suffix(".jpg")
