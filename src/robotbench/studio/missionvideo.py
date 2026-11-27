"""Render a saved mission run as an MP4 (``robotbench mission video``).

The video shows the run the way the Program tab replays it: the robot's parts move with the
trace's body poses (``g``), and the mission models move with ``f`` and ``fg`` from where the
field scene draws them (``studio.field.scene``). Everything is drawn with the LDraw part
meshes in pygfx, offscreen, on the mat image with the table and its walls.

The main view is a fixed three-quarter view that frames the robot's whole drive and the
mission's models. A top view of the whole table sits in the top right corner with the
robot's path so far. Plain text on the frame gives the run's name, the time, the score as it
changes, and short event lines. The last frame is held for ``hold`` seconds with the final
score.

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
INSET_W = 400
SUPERSAMPLE = 1.5
ELEVATION = 50  # degrees above the mat of the main view
AZIMUTH = 30  # degrees the main view turns from looking straight north
FOV = 35
MARGIN = 0.05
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
        if k == 0:
            prev, prev_passed = dict(missions), passed
            continue
        for mid in sorted(set(missions) | set(prev)):
            a, b = prev.get(mid, 0), missions.get(mid, 0)
            if a == b:
                continue
            gained = sorted(p for p in passed - prev_passed if p.startswith(mid + " "))
            lost = sorted(p for p in prev_passed - passed if p.startswith(mid + " "))
            if b > a:
                what = _lower_after_id(gained[0]) if gained else f"{mid} {names.get(mid, '')}"
                out.append((t, f"{what.strip()} at {t:.1f} s, +{b - a} points"))
            else:
                line = f"{mid} lost {a - b} points at {t:.1f} s"
                if lost:
                    line += f" ({_lower_after_id(lost[0])[len(mid) + 1 :]} stopped)"
                out.append((t, line))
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
        self.f_title = _font(30, bold=True)
        self.f_big = _font(26, bold=True)
        self.f_text = _font(21)
        self.f_small = _font(18)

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
        w = max(d.textlength(head, font=self.f_title), d.textlength(sub, font=self.f_text)) + 32
        self._panel(d, (16, 16, 16 + w, 112))
        d.text((32, 22), head, font=self.f_title, fill=dark)
        d.text((32, 62), sub, font=self.f_text, fill=gray)
        # Time and score under it.
        total, missions = _score_at(self.timeline, t)
        if final:
            total = self.final.get("total", total)
            missions = {k: v for k, v in (self.final.get("missions") or {}).items() if v}
        mine = missions.get(self.mid, 0) if self.mid else None
        lines = [f"Time {min(t, end_t):.1f} s"]
        if total is not None:
            lines.append(f"Score {total}")
        if mine is not None and self.full is not None:
            lines.append(f"{self.mid}: {mine} of {self.full} points")
        bw = max(d.textlength(s, font=self.f_big) for s in lines) + 32
        self._panel(d, (16, 124, 16 + bw, 132 + 36 * len(lines)))
        for k, s in enumerate(lines):
            d.text((32, 128 + 36 * k), s, font=self.f_big, fill=dark)
        # Bottom left: the last few event lines up to now.
        shown = [s for et, s in self.events if et <= t + 1e-6][-5:]
        if shown and not final:
            h = 14 + 30 * len(shown)
            ew = max(d.textlength(s, font=self.f_text) for s in shown) + 32
            y0 = SIZE[1] - 16 - h
            self._panel(d, (16, y0, 16 + ew, SIZE[1] - 16))
            for k, s in enumerate(shown):
                d.text((32, y0 + 8 + 30 * k), s, font=self.f_text, fill=dark)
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
        h = 40 + 34 * len(rows) + 10
        x0, y0 = (SIZE[0] - w) / 2, SIZE[1] - h - 30
        self._panel(d, (x0, y0, x0 + w, y0 + h), alpha=240)
        y = y0 + 20
        for r, f in zip(rows, fonts, strict=True):
            d.text((x0 + 30, y), r, font=f, fill=dark)
            y += 44 if f is self.f_title else 34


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


def _view_points(frames, mission_pts: np.ndarray, info) -> np.ndarray:
    """Scene points the main view must show: the robot's path and the mission's models."""
    pts = []
    for f in frames[:: max(1, len(frames) // 120)] + frames[-1:]:
        g = np.array(f["g"], float).reshape(-1, 16)
        pts.append(g[:, 12:15])
    robot = np.concatenate(pts)
    lo, hi = robot.min(0), robot.max(0)
    # The robot's body origins miss its outline and height, so pad them.
    pad = np.array([0.12, 0.0, 0.12])
    robot = np.array([lo - pad, hi + pad + np.array([0, 0.18, 0])])
    if len(mission_pts):
        robot = np.concatenate([robot, mission_pts])
    lo, hi = robot.min(0), robot.max(0)
    # At least 0.6 m across, so a short run still shows where it is.
    c = (lo + hi) / 2
    half = np.maximum((hi - lo) / 2, [0.3, 0.05, 0.3])
    x0, y0, x1, y1 = (v * 0.001 for v in info.walls_mm)
    lo = np.array([max(c[0] - half[0], x0), 0.0, max(c[2] - half[2], -y1)])
    hi = np.array([min(c[0] + half[0], x1), c[1] + half[1], min(c[2] + half[2], -y0)])
    corners = np.array(
        [[a, b, cc] for a in (lo[0], hi[0]) for b in (lo[1], hi[1]) for cc in (lo[2], hi[2])]
    )
    return corners


def _camera(points: np.ndarray, info, gfx):
    """A perspective camera from the south, turned toward the table's far side, that fits
    ``points`` in the frame with a small margin. It moves the target and the distance until
    the projected points are centered and fill the frame."""
    from robotbench.render.scene import view_direction

    c = points.mean(0)
    mid_x = (info.walls_mm[0] + info.walls_mm[2]) / 2 * 0.001
    az = AZIMUTH if c[0] < mid_x else -AZIMUTH  # look across the table toward its far side
    d, _ = view_direction(f"{az},{ELEVATION}")
    d = d / np.linalg.norm(d)
    cam = gfx.PerspectiveCamera(FOV, SIZE[0] / SIZE[1])
    cam.world.reference_up = (0, 1, 0)
    target = (points.min(0) + points.max(0)) / 2
    dist = float(np.linalg.norm(points.max(0) - points.min(0))) * 1.5 + 0.2
    pts = np.c_[points, np.ones(len(points))]
    fill = 1 - 2 * MARGIN
    for _ in range(40):
        cam.local.position = target + d * dist
        cam.look_at(target)
        clip = pts @ np.asarray(cam.camera_matrix, float).T
        ndc = clip[:, :2] / clip[:, 3:4]
        lo, hi = ndc.min(0), ndc.max(0)
        mid, half = (lo + hi) / 2, (hi - lo) / 2
        right = np.cross(-d, (0, 1, 0))
        right /= np.linalg.norm(right)
        up = np.cross(right, -d)
        # Move the target toward the projected middle, then the camera in or out.
        scale = dist * math.tan(math.radians(FOV) / 2)
        target = target + right * mid[0] * scale * SIZE[0] / SIZE[1] + up * mid[1] * scale
        dist *= max(half.max() / fill, 0.5)
        if abs(half.max() - fill) < 0.01 and np.abs(mid).max() < 0.01:
            break
    cam.local.position = target + d * dist
    cam.look_at(target)
    cam.depth_range = (max(0.02, dist * 0.05), dist * 4 + 4)
    return cam


def _inset_camera(info, gfx, size: tuple[int, int]):
    x0, y0, x1, y1 = info.walls_mm
    t = info.wall_thickness_mm
    w, h = (x1 - x0 + 2 * t) * 0.001, (y1 - y0 + 2 * t) * 0.001
    aspect = size[0] / size[1]
    if w / h < aspect:
        w = h * aspect
    else:
        h = w / aspect
    cam = gfx.OrthographicCamera(w, h, maintain_aspect=False)
    cx, cy = (x0 + x1) / 2 * 0.001, (y0 + y1) / 2 * 0.001
    cam.local.position = (cx, 3.0, -cy)
    cam.world.reference_up = (0, 0, -1)
    cam.look_at((cx, 0.0, -cy))
    cam.depth_range = (0.5, 5.0)
    # Mat mm to inset pixels.
    sx = size[0] / (w * 1000)
    to_px = lambda x, y: (size[0] / 2 + (x - cx * 1000) * sx, size[1] / 2 - (y - cy * 1000) * sx)  # noqa: E731
    return cam, to_px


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
    from PIL import Image, ImageDraw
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
    cam = _camera(_view_points(frames, mission_pts, info), info, gfx)
    inset_size = (INSET_W, int(INSET_W * (info.surface_mm[1] / info.surface_mm[0])))
    inset_cam, to_px = _inset_camera(info, gfx, inset_size)
    _lights(scene, cam, gfx)
    inset_scene = gfx.Scene()
    inset_scene.add(gfx.Background.from_color(BACKGROUND))
    inset_scene.add(gfx.AmbientLight(intensity=1.6))
    sun = gfx.DirectionalLight(intensity=1.2)
    sun.local.position = (0.3, 1.0, 0.4)
    inset_scene.add(sun)
    # The inset draws the same objects: pygfx objects can be in one scene only, so the
    # inset gets its own copies of the table and parts.
    inset_scene.add(_table(info, gfx))
    robot2 = Parts(catalog, colors, r_items)
    models2 = Parts(catalog, colors, f_items)
    inset_scene.add(robot2.root)
    inset_scene.add(models2.root)
    inset_scene.add(inset_cam)

    canvas = RenderCanvas(size=SIZE, pixel_ratio=1)
    renderer = gfx.renderers.WgpuRenderer(canvas, pixel_ratio=SUPERSAMPLE)
    canvas2 = RenderCanvas(size=inset_size, pixel_ratio=1)
    renderer2 = gfx.renderers.WgpuRenderer(canvas2, pixel_ratio=2)
    overlay = Overlay(result, started, done, frames)

    def render(frame: dict) -> tuple[Image.Image, Image.Image]:
        rw = _robot_world(frame, robot.base, r_groups)
        fw = _field_world(frame, models.base, f_owner, f_group)
        robot.set(rw)
        models.set(fw)
        robot2.set(rw)
        models2.set(fw)
        canvas.request_draw(lambda: renderer.render(scene, cam))
        main = Image.fromarray(np.asarray(canvas.draw())[..., :3])
        canvas2.request_draw(lambda: renderer2.render(inset_scene, inset_cam))
        ins = Image.fromarray(np.asarray(canvas2.draw())[..., :3])
        return main, ins

    path_px: list[tuple[float, float]] = []

    def compose(main, ins, t, final=False):
        img = overlay.draw(main, t, end_t, final=final)
        ins = ins.convert("RGBA")
        d = ImageDraw.Draw(ins)
        if len(path_px) > 1:
            d.line(path_px, fill=(20, 110, 220, 255), width=3)
        if path_px:
            x, y = path_px[-1]
            d.ellipse((x - 5, y - 5, x + 5, y + 5), fill=(220, 40, 40, 255))
        d.rectangle((0, 0, ins.size[0] - 1, ins.size[1] - 1), outline=(120, 128, 138, 255), width=2)
        img.paste(ins, (SIZE[0] - ins.size[0] - 16, 16))
        return np.asarray(img.convert("RGB"))

    out.parent.mkdir(parents=True, exist_ok=True)
    writer = imageio_ffmpeg.write_frames(
        str(out),
        SIZE,
        fps=fps,
        codec="libx264",
        pix_fmt_in="rgb24",
        pix_fmt_out="yuv420p",
        quality=8,
        macro_block_size=8,
        output_params=["-preset", "medium", "-movflags", "+faststart"],
    )
    writer.send(None)
    times = [f["t"] for f in frames]
    n_video = int(math.floor(end_t * fps + 1e-6)) + 1
    k = 0
    last = None
    for i in range(n_video):
        t = i / fps
        while k + 1 < len(frames) and times[k + 1] <= t + 1e-6:
            k += 1
        fr = frames[k]
        path_px.append(to_px(*_robot_xy(fr)))
        if last is None or last[0] is not fr:
            main, ins = render(fr)
            last = (fr, main, ins)
        writer.send(compose(last[1], last[2], t))
    final = compose(last[1], last[2], end_t, final=True)
    for _ in range(int(round(hold * fps))):
        writer.send(final)
    writer.close()
    return out
