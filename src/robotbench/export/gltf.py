"""Export a model as glTF 2.0 (.glb), with an animation when simulation frames are given.

glTF uses meters with +Y up. Points convert as (x, -y, -z) * 0.0004 from LDraw, which is a
proper rotation, so face winding is kept. Each rigid body is a node whose children are the
body's parts at their placed positions. The animation moves the body nodes, so a viewer
plays the mechanism without knowing anything about joints.
"""

from __future__ import annotations

import os
import struct
from pathlib import Path

import numpy as np

from robotbench.ldraw.colors import ColorTable, lookup
from robotbench.tdl.assemble import Assembly

SCALE = 0.0004
C4 = np.diag([SCALE, -SCALE, -SCALE, 1.0])
C4_INV = np.linalg.inv(C4)


def _to_gltf(m: np.ndarray) -> np.ndarray:
    return C4 @ m @ C4_INV


def _quat(r: np.ndarray) -> np.ndarray:
    """Rotation matrix to quaternion (x, y, z, w)."""
    from scipy.spatial.transform import Rotation

    return Rotation.from_matrix(r).as_quat()


class _Blob:
    def __init__(self):
        self.data = bytearray()
        self.views: list[dict] = []
        self.accessors: list[dict] = []

    def add(
        self, arr: np.ndarray, kind: str, comp: int, target: int | None = None, minmax: bool = False
    ) -> int:
        while len(self.data) % 4:
            self.data.append(0)
        raw = np.ascontiguousarray(arr).tobytes()
        view = {"buffer": 0, "byteOffset": len(self.data), "byteLength": len(raw)}
        if target:
            view["target"] = target
        self.data.extend(raw)
        self.views.append(view)
        acc = {
            "bufferView": len(self.views) - 1,
            "componentType": comp,
            "count": int(arr.shape[0]),
            "type": kind,
        }
        if minmax:
            acc["min"] = arr.min(0).astype(float).tolist() if arr.ndim > 1 else [float(arr.min())]
            acc["max"] = arr.max(0).astype(float).tolist() if arr.ndim > 1 else [float(arr.max())]
        self.accessors.append(acc)
        return len(self.accessors) - 1


class _Meshes:
    """glTF meshes and materials for LDraw parts, one mesh per part and main color."""

    def __init__(self, cat, blob: _Blob):
        self.cat = cat
        self.table = ColorTable(cat.library.ldconfig)
        self.blob = blob
        self.materials: list[dict] = []
        self._mat_index: dict[tuple, int] = {}
        self.meshes: list[dict] = []
        self._mesh_index: dict[tuple[str, int], int] = {}

    def material(self, rgba, two: bool, finish: str) -> int:
        key = (tuple(round(c, 4) for c in rgba), two, finish)
        if key not in self._mat_index:
            lin = [c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4 for c in rgba[:3]]
            m = {
                "pbrMetallicRoughness": {
                    "baseColorFactor": [*lin, rgba[3]],
                    "metallicFactor": 1.0 if finish in ("CHROME", "METAL") else 0.0,
                    "roughnessFactor": 0.35,
                },
                "doubleSided": bool(two or rgba[3] < 1),
            }
            if rgba[3] < 0.999:
                m["alphaMode"] = "BLEND"
            self.materials.append(m)
            self._mat_index[key] = len(self.materials) - 1
        return self._mat_index[key]

    def mesh(self, ldraw: str, main: int) -> int:
        key = (ldraw, main)
        if key in self._mesh_index:
            return self._mesh_index[key]
        blob, table = self.blob, self.table
        pm = self.cat.meshes.get(ldraw)
        pos = (pm.positions.astype(np.float64) * [SCALE, -SCALE, -SCALE]).astype(np.float32)
        nrm = (pm.normals.astype(np.float64) * [1, -1, -1]).astype(np.float32)
        a_pos = blob.add(pos, "VEC3", 5126, 34962, minmax=True)
        a_nrm = blob.add(nrm, "VEC3", 5126, 34962)
        prims = []
        for code, start, count, two in pm.groups:
            idx = pm.indices[start : start + count].astype(np.uint32).ravel()
            a_idx = blob.add(idx, "SCALAR", 5125, 34963)
            base = main if code == 16 else code
            finish = table.get(base).finish if code >= 0 else ""
            prims.append(
                {
                    "attributes": {"POSITION": a_pos, "NORMAL": a_nrm},
                    "indices": a_idx,
                    "material": self.material(table.resolve(code, main), two, finish),
                }
            )
        self.meshes.append({"name": ldraw, "primitives": prims})
        self._mesh_index[key] = len(self.meshes) - 1
        return self._mesh_index[key]


def _write_glb(path: str | Path, gltf: dict, blob: _Blob) -> Path:
    import json

    while len(blob.data) % 4:
        blob.data.append(0)
    gltf["accessors"] = blob.accessors
    gltf["bufferViews"] = blob.views
    gltf["buffers"] = [{"byteLength": len(blob.data)}]
    js = json.dumps(gltf, separators=(",", ":")).encode()
    while len(js) % 4:
        js += b" "
    out = Path(path)
    out.parent.mkdir(parents=True, exist_ok=True)
    total = 12 + 8 + len(js) + 8 + len(blob.data)
    # Write to a temporary name first, so a reader never sees half a file.
    tmp = out.with_name(out.name + f".{os.getpid()}.tmp")
    with open(tmp, "wb") as f:
        f.write(struct.pack("<III", 0x46546C67, 2, total))
        f.write(struct.pack("<II", len(js), 0x4E4F534A))
        f.write(js)
        f.write(struct.pack("<II", len(blob.data), 0x004E4942))
        f.write(bytes(blob.data))
    os.replace(tmp, out)
    return out


def export_part_glb(catalog, ldraw: str, color: int, path: str | Path) -> Path:
    """Write one LDraw part in one main color as a .glb with a single node at the origin.

    The node has no transform, so a viewer places the part with the matrix
    ``C4 @ placement @ C4_INV`` from ``gltf_matrix``."""
    blob = _Blob()
    ms = _Meshes(catalog, blob)
    mi = ms.mesh(ldraw, color)
    gltf = {
        "asset": {"version": "2.0", "generator": "robotbench"},
        "scene": 0,
        "scenes": [{"nodes": [0]}],
        "nodes": [{"name": ldraw, "mesh": mi}],
        "meshes": ms.meshes,
        "materials": ms.materials,
    }
    return _write_glb(path, gltf, blob)


def gltf_matrix(m: np.ndarray) -> np.ndarray:
    """An LDraw placement matrix (LDU, -Y up) in glTF axes and meters."""
    return _to_gltf(m)


def export_glb(asm: Assembly, path: str | Path, frames=None, name: str = "simulation") -> Path:
    """Write a .glb. ``frames`` is a ``kinematics.Frames`` result, or None for a still."""
    blob = _Blob()
    ms = _Meshes(asm.catalog, blob)
    table = ms.table
    mesh = ms.mesh

    nodes: list[dict] = []
    body_nodes: list[int] = []
    groups: list[list] = []
    if frames is not None:
        mech = frames.mech
        groups = mech.bodies
    else:
        groups = [[(i.id, b.name) for i in asm.placed() for b in i.part.bodies]]
    for g, keys in enumerate(groups):
        children = []
        for iid, bname in keys:
            inst = asm.instances[iid]
            if inst.hidden:
                continue
            body = inst.part.body(bname)
            color = inst.color
            if body.color is not None:
                color = lookup(table, body.color) or color
            m = _to_gltf(inst.matrix @ body.matrix)
            nodes.append(
                {
                    "name": f"{iid}.{bname}" if bname != "main" else iid,
                    "mesh": mesh(body.ldraw, color),
                    "matrix": m.T.ravel().tolist(),  # glTF matrices are column-major
                }
            )
            children.append(len(nodes) - 1)
        nodes.append({"name": f"body{g}", "children": children})
        body_nodes.append(len(nodes) - 1)
    nodes.append({"name": asm.name or "model", "children": body_nodes})
    root = len(nodes) - 1

    animations = []
    if frames is not None:
        times = frames.times.astype(np.float32)
        a_t = blob.add(times, "SCALAR", 5126, minmax=True)
        samplers, channels = [], []
        for g, node in enumerate(body_nodes):
            poses = frames.poses[:, g]
            if np.allclose(poses, poses[0], atol=1e-9):
                continue
            mats = np.array([_to_gltf(p) for p in poses])
            tr = mats[:, :3, 3].astype(np.float32)
            q = np.array([_quat(m[:3, :3]) for m in mats])
            # Keep consecutive quaternions in one hemisphere so interpolation takes the
            # short way round.
            for k in range(1, len(q)):
                if float(q[k] @ q[k - 1]) < 0:
                    q[k] = -q[k]
            for target, arr, kind in (
                ("translation", tr, "VEC3"),
                ("rotation", q.astype(np.float32), "VEC4"),
            ):
                a_out = blob.add(arr, kind, 5126)
                samplers.append({"input": a_t, "output": a_out, "interpolation": "LINEAR"})
                channels.append(
                    {"sampler": len(samplers) - 1, "target": {"node": node, "path": target}}
                )
        if channels:
            animations.append({"name": name, "samplers": samplers, "channels": channels})

    gltf = {
        "asset": {"version": "2.0", "generator": "robotbench"},
        "scene": 0,
        "scenes": [{"nodes": [root]}],
        "nodes": nodes,
        "meshes": ms.meshes,
        "materials": ms.materials,
    }
    if animations:
        gltf["animations"] = animations
    return _write_glb(path, gltf, blob)


def write_viewer(glb: str | Path, html: str | Path, title: str = "Model") -> Path:
    """An HTML page that plays the .glb with three.js. The .glb is embedded, so the page
    works when opened straight from disk."""
    import base64
    from importlib import resources

    template = resources.files("robotbench.data").joinpath("viewer.html").read_text(encoding="utf-8")
    data = base64.b64encode(Path(glb).read_bytes()).decode()
    page = template.replace("__TITLE__", title).replace("__GLB_BASE64__", data)
    out = Path(html)
    out.write_text(page, encoding="utf-8")
    return out
