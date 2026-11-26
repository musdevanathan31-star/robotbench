"""Turn a loaded Model into a pygfx scene, and set up cameras and outlines.

Models stay in LDraw coordinates (LDU, -Y up). The scene root applies a 180-degree turn about
X, which makes +Y up and puts the LDraw front (-Z) toward a camera on +Z. The turn is a
proper rotation, so face winding stays valid.

Outlines come from the LDraw edge lines (type 2), always drawn, and the conditional lines
(type 5), drawn only where the current view makes them a silhouette. Conditional lines
depend on the camera, so ``Outlines.update`` runs once per view.
"""

from __future__ import annotations

from collections import defaultdict
from dataclasses import dataclass

import numpy as np
import pygfx as gfx

from robotbench.ldraw.colors import ColorTable
from robotbench.ldraw.flatten import PartMesh
from robotbench.ldraw.model import Model

TO_SCENE = np.diag([1.0, -1.0, -1.0, 1.0])  # LDraw (-Y up) to scene (+Y up)

# View directions (from the target toward the camera) and up vectors, in scene coordinates.
VIEWS: dict[str, tuple[tuple[float, float, float], tuple[float, float, float]]] = {
    "iso": ((0.612, 0.5, 0.612), (0, 1, 0)),
    "iso-back": ((-0.612, 0.5, -0.612), (0, 1, 0)),
    "front": ((0, 0, 1), (0, 1, 0)),
    "back": ((0, 0, -1), (0, 1, 0)),
    "left": ((-1, 0, 0), (0, 1, 0)),
    "right": ((1, 0, 0), (0, 1, 0)),
    "top": ((0, 1, 0), (0, 0, -1)),
    "bottom": ((0, -1, 0), (0, 0, 1)),
}


@dataclass
class View:
    eye: np.ndarray  # camera position, scene coordinates
    target: np.ndarray
    up: np.ndarray
    perspective: bool
    extent: tuple[float, float]  # orthographic width and height in LDU

    @property
    def forward(self) -> np.ndarray:
        f = self.target - self.eye
        return f / np.linalg.norm(f)


def _instance_matrices(model: Model, items) -> np.ndarray:
    return np.stack([TO_SCENE @ inst.matrix for inst in items])


class SceneBuilder:
    """Builds instanced meshes grouped by part, main color and face color."""

    def __init__(self, model: Model, colors: ColorTable, hidden: set[str] | None = None):
        self.model = model
        self.colors = colors
        self.hidden = hidden or set()
        self.root = gfx.Group()
        self.triangles = 0
        self._geometries: dict[tuple[str, int, bool], gfx.Geometry] = {}
        self._materials: dict[tuple[int, bool], gfx.Material] = {}

    def _geometry(self, mesh: PartMesh, start: int, count: int, code: int, two: bool):
        key = (mesh.name, code, two)
        geo = self._geometries.get(key)
        if geo is None:
            idx = mesh.indices[start : start + count]
            used, local = np.unique(idx, return_inverse=True)
            geo = gfx.Geometry(
                positions=mesh.positions[used],
                normals=mesh.normals[used],
                indices=local.reshape(-1, 3).astype(np.uint32),
            )
            self._geometries[key] = geo
        return geo

    def _material(self, rgba, two_sided: bool) -> gfx.Material:
        key = (hash(tuple(round(c, 4) for c in rgba)), two_sided)
        mat = self._materials.get(key)
        if mat is None:
            transparent = rgba[3] < 0.999
            mat = gfx.MeshPhongMaterial(
                color=rgba,
                shininess=18,
                specular="#333333",
                side="both" if two_sided or transparent else "front",
                alpha_mode="blend" if transparent else "solid",
            )
            self._materials[key] = mat
        return mat

    def build(self) -> gfx.Group:
        groups: dict[tuple[str, int], list] = defaultdict(list)
        for inst in self.model.instances:
            if inst.part in self.hidden:
                continue
            groups[(inst.part, inst.color)].append(inst)
        for (part, main), items in groups.items():
            mesh = self.model.mesh(part)
            mats = _instance_matrices(self.model, items)
            for code, start, count, two in mesh.groups:
                rgba = self.colors.resolve(code, main)
                geo = self._geometry(mesh, start, count, code, two)
                obj = gfx.InstancedMesh(geo, self._material(rgba, two), len(items))
                # pygfx stores instance matrices transposed (see InstancedMesh.set_matrix_at).
                obj.instance_buffer.data["matrix"] = mats.transpose(0, 2, 1)
                obj.instance_buffer.update_full()
                self.root.add(obj)
                self.triangles += count * len(items)
        return self.root


class Outlines:
    """World-space outline segments for a model, with per-view conditional line culling."""

    def __init__(
        self,
        model: Model,
        colors: ColorTable,
        hidden: set[str] | None = None,
        thickness: float = 1.4,
    ):
        hidden = hidden or set()
        e_pts, e_col, c_pts, c_col = [], [], [], []
        color_cache: dict[tuple[int, int], tuple] = {}

        def rgba(code: int, main: int):
            k = (code, main)
            if k not in color_cache:
                color_cache[k] = self._line_color(colors, code, main)
            return color_cache[k]

        for inst in model.instances:
            if inst.part in hidden:
                continue
            mesh = model.mesh(inst.part)
            m = TO_SCENE @ inst.matrix
            rot, tr = m[:3, :3], m[:3, 3]
            if len(mesh.edges):
                e_pts.append(mesh.edges.reshape(-1, 3) @ rot.T + tr)
                e_col.append(self._colors_for(mesh.edge_colors, inst.color, rgba))
            if len(mesh.conds):
                c_pts.append(mesh.conds.reshape(-1, 3) @ rot.T + tr)
                c_col.append(self._colors_for(mesh.cond_colors, inst.color, rgba))
        self.edges = np.concatenate(e_pts).reshape(-1, 2, 3) if e_pts else np.zeros((0, 2, 3))
        self.edge_rgba = np.concatenate(e_col) if e_col else np.zeros((0, 4))
        self.conds = np.concatenate(c_pts).reshape(-1, 4, 3) if c_pts else np.zeros((0, 4, 3))
        self.cond_rgba = np.concatenate(c_col) if c_col else np.zeros((0, 4))
        self.material = gfx.LineSegmentMaterial(thickness=thickness, color_mode="vertex", aa=True)
        self.line: gfx.WorldObject | None = None

    @staticmethod
    def _line_color(colors: ColorTable, code: int, main: int):
        # Lines take the edge color of the face color they outline. A line coded 16 or a
        # fixed face color means "draw in this color's edge color" in instruction style.
        if code == 24 or code < 0:
            return colors.resolve(code, main)
        base = main if code == 16 else code
        return (*colors.get(base).edge, 1.0)

    @staticmethod
    def _colors_for(codes: np.ndarray, main: int, rgba) -> np.ndarray:
        uniq, inv = np.unique(codes, return_inverse=True)
        table = np.array([rgba(int(c), main) for c in uniq], np.float32)
        return table[inv.ravel()]

    def visible_conditionals(self, view: View) -> np.ndarray:
        """Mask of conditional lines whose two control points fall on the same side."""
        if len(self.conds) == 0:
            return np.zeros(0, bool)
        fwd = view.forward
        right = np.cross(fwd, view.up)
        right /= np.linalg.norm(right)
        up = np.cross(right, fwd)
        pts = self.conds.reshape(-1, 3) - view.eye
        x, y = pts @ right, pts @ up
        if view.perspective:
            z = np.maximum(pts @ fwd, 1e-6)
            x, y = x / z, y / z
        p = np.stack([x, y], axis=1).reshape(-1, 4, 2)
        d = p[:, 1] - p[:, 0]
        a = d[:, 0] * (p[:, 2, 1] - p[:, 0, 1]) - d[:, 1] * (p[:, 2, 0] - p[:, 0, 0])
        b = d[:, 0] * (p[:, 3, 1] - p[:, 0, 1]) - d[:, 1] * (p[:, 3, 0] - p[:, 0, 0])
        return a * b > 0

    def update(self, view: View, bias: float = 0.6) -> gfx.WorldObject:
        """Build the line object for this view. Lines move ``bias`` LDU toward the camera so
        they draw over the faces they lie on."""
        mask = self.visible_conditionals(view)
        segs = np.concatenate([self.edges, self.conds[mask][:, :2]]).reshape(-1, 3)
        cols = np.concatenate([self.edge_rgba, self.cond_rgba[mask]])
        if view.perspective:
            to_eye = view.eye - segs
            segs = segs + bias * to_eye / np.linalg.norm(to_eye, axis=1, keepdims=True)
        else:
            segs = segs - bias * view.forward
        cols = np.repeat(cols, 2, axis=0)
        if len(segs) == 0:
            self.line = gfx.Group()
            return self.line
        geo = gfx.Geometry(positions=segs.astype(np.float32), colors=cols.astype(np.float32))
        self.line = gfx.Line(geo, self.material)
        return self.line

    @property
    def segment_count(self) -> int:
        return len(self.edges) + len(self.conds)


def corner_points(model: Model, hidden: set[str] | None = None) -> np.ndarray:
    """Bounding box corners of every instance, in scene coordinates."""
    hidden = hidden or set()
    corners = np.array([[x, y, z] for x in (0, 1) for y in (0, 1) for z in (0, 1)], float)
    pts = []
    for inst in model.instances:
        if inst.part in hidden:
            continue
        b = model.mesh(inst.part).bbox
        local = b[0] + corners * (b[1] - b[0])
        m = TO_SCENE @ inst.matrix
        pts.append(local @ m[:3, :3].T + m[:3, 3])
    return np.concatenate(pts) if pts else np.zeros((8, 3))


def view_direction(view: str) -> tuple[np.ndarray, np.ndarray]:
    """Direction from the target toward the camera, and the up vector, for a view string."""
    if view in VIEWS:
        return tuple(np.array(v, float) for v in VIEWS[view])
    try:
        az, el = (np.radians(float(v)) for v in view.split(","))
    except ValueError:
        raise ValueError(
            f"unknown view {view!r}; use one of {', '.join(VIEWS)} or AZ,EL in degrees"
        ) from None
    d = np.array([np.sin(az) * np.cos(el), np.sin(el), np.cos(az) * np.cos(el)])
    up = np.array([0.0, 1.0, 0.0])
    if abs(d[1]) > 0.999:
        up = np.array([-np.sin(az), 0.0, -np.cos(az)]) * np.sign(d[1])
    return d, up


def fit_view(
    points: np.ndarray,
    view: str,
    aspect: float,
    perspective: bool = False,
    margin: float = 0.06,
    fov: float = 30.0,
) -> View:
    """Place a camera for a view so that all points fit with a margin.

    ``view`` is a name from VIEWS or "AZ,EL" in degrees. The azimuth turns from the front (+Z in
    the scene, LDraw -Z) toward the right (+X), and the elevation is the angle above the horizon,
    so "45,30" is close to "iso".
    """
    direction, up = view_direction(view)
    direction /= np.linalg.norm(direction)
    lo, hi = points.min(0), points.max(0)
    target = (lo + hi) / 2
    radius = float(np.linalg.norm(hi - lo) / 2) or 1.0
    fwd = -direction
    right = np.cross(fwd, up)
    right /= np.linalg.norm(right)
    cam_up = np.cross(right, fwd)
    rel = points - target
    x, y = rel @ right, rel @ cam_up
    # Center on the projected extents, which are tighter than the bounding sphere.
    target = target + right * (x.max() + x.min()) / 2 + cam_up * (y.max() + y.min()) / 2
    w = (x.max() - x.min()) * (1 + 2 * margin)
    h = (y.max() - y.min()) * (1 + 2 * margin)
    if w / max(h, 1e-9) < aspect:
        w = h * aspect
    else:
        h = w / aspect
    if perspective:
        # Closest distance at which every point is inside the frustum, with the margin.
        tan_y = np.tan(np.radians(fov) / 2) / (1 + 2 * margin)
        tan_x = tan_y * aspect
        rel = points - target
        depth = rel @ direction  # how far each point sits toward the camera
        x, y = np.abs(rel @ right), np.abs(rel @ cam_up)
        dist = float(np.max(np.maximum(x / tan_x, y / tan_y) + depth))
        h = 2 * dist * np.tan(np.radians(fov) / 2)
        w = h * aspect
    else:
        dist = 3 * radius
    eye = target + direction * dist
    return View(eye, target, cam_up, perspective, (w, h))


def make_camera(view: View, radius: float, fov: float = 30.0) -> gfx.Camera:
    if view.perspective:
        cam = gfx.PerspectiveCamera(fov, view.extent[0] / view.extent[1])
    else:
        cam = gfx.OrthographicCamera(view.extent[0], view.extent[1], maintain_aspect=False)
    cam.local.position = view.eye
    cam.world.reference_up = view.up
    cam.look_at(view.target)
    dist = float(np.linalg.norm(view.eye - view.target))
    cam.depth_range = (max(dist - 2 * radius, dist * 0.01), dist + 2 * radius)
    return cam
