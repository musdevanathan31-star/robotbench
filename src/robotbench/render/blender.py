"""High-quality stills through Blender (``bpy`` from PyPI, the ``blender`` extra).

The scene is built straight from the flattened part meshes and placed transforms, so it
matches the built-in renderer exactly. LDraw units become meters (1 LDU = 0.4 mm) and LDraw
axes (-Y up, -Z front) become Blender axes (+Z up, -Y front). Cycles renders on the GPU
with OptiX or CUDA when one is available.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np

from robotbench.ldraw.colors import ColorTable
from robotbench.ldraw.model import Model

LDU = 0.0004  # meters
# LDraw (x, y, z) -> Blender (x, z, -y)
TO_BLENDER = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)
# Scene coordinates of the built-in renderer (x, -y, -z of LDraw) -> Blender
SCENE_TO_BLENDER = TO_BLENDER @ np.diag([1.0, -1.0, -1.0])


def _material(bpy, name: str, color, finish: str):
    mat = bpy.data.materials.get(name)
    if mat is not None:
        return mat
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    r, g, b, a = color
    # LDraw colors are sRGB; Blender wants linear values.
    lin = [c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4 for c in (r, g, b)]
    bsdf.inputs["Base Color"].default_value = (*lin, 1.0)
    bsdf.inputs["Roughness"].default_value = 0.28
    if "Specular IOR Level" in bsdf.inputs:
        bsdf.inputs["Specular IOR Level"].default_value = 0.5
    if a < 0.999:
        bsdf.inputs["Transmission Weight"].default_value = 0.95
        bsdf.inputs["Roughness"].default_value = 0.05
        bsdf.inputs["IOR"].default_value = 1.49
    if finish in ("CHROME", "METAL", "MATTE_METALLIC", "PEARLESCENT"):
        bsdf.inputs["Metallic"].default_value = 1.0
        bsdf.inputs["Roughness"].default_value = 0.12 if finish == "CHROME" else 0.3
    if finish == "RUBBER":
        bsdf.inputs["Roughness"].default_value = 0.75
    return mat


def _mesh_data(bpy, model: Model, part: str, main: int, colors: ColorTable):
    key = f"{part}|{main}"
    me = bpy.data.meshes.get(key)
    if me is not None:
        return me
    pm = model.mesh(part)
    me = bpy.data.meshes.new(key)
    pos = pm.positions.astype(np.float64)
    tris = pm.indices.astype(np.int64)
    me.from_pydata(pos.tolist(), [], tris.tolist())
    mats = []
    mat_index = np.zeros(len(tris), np.int64)
    for code, start, count, _two in pm.groups:
        rgba = colors.resolve(code, main)
        base = main if code == 16 else code
        finish = colors.get(base).finish if code in (16,) or code >= 0 else ""
        name = f"c{base}" if code in (16,) or code >= 0 else f"e{code}"
        mat = _material(bpy, name, rgba, finish)
        if mat.name not in [m.name for m in mats]:
            mats.append(mat)
        mat_index[start : start + count] = [m.name for m in mats].index(mat.name)
    for m in mats:
        me.materials.append(m)
    me.polygons.foreach_set("material_index", mat_index.astype(np.int32))
    me.polygons.foreach_set("use_smooth", np.ones(len(tris), bool))
    # Per-corner normals from the smoothed LDraw mesh.
    corner_normals = pm.normals[tris.ravel()].astype(np.float64)
    me.normals_split_custom_set(corner_normals.tolist())
    me.update()
    return me


def _gpu(bpy, scene) -> str:
    prefs = bpy.context.preferences.addons["cycles"].preferences
    for kind in ("OPTIX", "CUDA", "HIP", "ONEAPI", "METAL"):
        try:
            prefs.compute_device_type = kind
            prefs.get_devices()
        except TypeError:
            continue
        devs = [d for d in prefs.devices if d.type == kind]
        if devs:
            for d in prefs.devices:
                d.use = d.type == kind
            scene.cycles.device = "GPU"
            return kind
    scene.cycles.device = "CPU"
    return "CPU"


def render_blender(
    model: Model,
    out: str | Path,
    view: str = "iso",
    size: tuple[int, int] = (1600, 1200),
    samples: int = 128,
    perspective: bool = True,
    hidden: set[str] | None = None,
) -> dict:
    import bpy
    from mathutils import Matrix

    from robotbench.render.offscreen import color_table
    from robotbench.render.scene import corner_points, fit_view

    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    colors = color_table(model)
    hidden = hidden or set()
    conv = np.eye(4)
    conv[:3, :3] = TO_BLENDER * LDU
    for k, inst in enumerate(model.instances):
        if inst.part in hidden:
            continue
        me = _mesh_data(bpy, model, inst.part, inst.color, colors)
        ob = bpy.data.objects.new(f"{k:04d}_{inst.part}", me)
        ob.matrix_world = Matrix((conv @ inst.matrix).tolist())
        scene.collection.objects.link(ob)

    # Camera framed like the built-in renderer, converted to Blender axes.
    pts = corner_points(model, hidden)
    vw = fit_view(pts, view, size[0] / size[1], perspective, fov=30.0)
    eye = SCENE_TO_BLENDER @ vw.eye * LDU
    target = SCENE_TO_BLENDER @ vw.target * LDU
    up = SCENE_TO_BLENDER @ vw.up
    cam_data = bpy.data.cameras.new("cam")
    cam = bpy.data.objects.new("cam", cam_data)
    scene.collection.objects.link(cam)
    fwd = (target - eye) / np.linalg.norm(target - eye)
    right = np.cross(fwd, up)
    right /= np.linalg.norm(right)
    cup = np.cross(right, fwd)
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3] = right, cup, -fwd, eye
    cam.matrix_world = Matrix(m.tolist())
    if perspective:
        cam_data.type = "PERSP"
        cam_data.sensor_fit = "VERTICAL"
        cam_data.angle_y = np.radians(30.0)
    else:
        cam_data.type = "ORTHO"
        cam_data.ortho_scale = max(vw.extent) * LDU
    dist = float(np.linalg.norm(eye - target))
    cam_data.clip_start = dist * 0.01
    cam_data.clip_end = dist * 10
    scene.camera = cam

    # Floor under the model for contact shadows.
    lo = (pts @ SCENE_TO_BLENDER.T * LDU).min(0)
    hi = (pts @ SCENE_TO_BLENDER.T * LDU).max(0)
    span = float(np.max(hi - lo)) * 8
    bpy.ops.mesh.primitive_plane_add(
        size=span, location=((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2])
    )
    floor = bpy.context.active_object
    fm = bpy.data.materials.new("floor")
    fm.use_nodes = True
    fb = fm.node_tree.nodes.get("Principled BSDF")
    fb.inputs["Base Color"].default_value = (0.9, 0.9, 0.9, 1)
    fb.inputs["Roughness"].default_value = 0.9
    floor.data.materials.append(fm)

    # Soft studio light: a bright world plus a large key area light and a fill.
    world = bpy.data.worlds.new("world")
    scene.world = world
    world.use_nodes = True
    world.node_tree.nodes["Background"].inputs["Color"].default_value = (1, 1, 1, 1)
    world.node_tree.nodes["Background"].inputs["Strength"].default_value = 0.35
    size_m = float(np.linalg.norm(hi - lo))
    for name, rel, energy, area in (
        ("key", (-1.2, -1.0, 2.0), 900.0, 1.5),
        ("fill", (1.5, -0.6, 0.8), 250.0, 2.5),
        ("rim", (0.5, 1.6, 1.4), 300.0, 1.0),
    ):
        ld = bpy.data.lights.new(name, "AREA")
        ld.energy = energy * size_m**2
        ld.size = area * size_m
        lo_ = bpy.data.objects.new(name, ld)
        center = (lo + hi) / 2
        lo_.location = (center + np.array(rel) * size_m * 2).tolist()
        tr = lo_.constraints.new("TRACK_TO")
        tgt = bpy.data.objects.new(name + "_target", None)
        tgt.location = center.tolist()
        scene.collection.objects.link(tgt)
        tr.target = tgt
        tr.track_axis = "TRACK_NEGATIVE_Z"
        tr.up_axis = "UP_Y"
        scene.collection.objects.link(lo_)

    scene.render.engine = "CYCLES"
    device = _gpu(bpy, scene)
    scene.cycles.samples = samples
    scene.cycles.use_denoising = True
    scene.render.resolution_x, scene.render.resolution_y = size
    scene.render.resolution_percentage = 100
    scene.view_settings.view_transform = (
        "AgX"
        if "AgX"
        in [
            v.identifier for v in scene.view_settings.bl_rna.properties["view_transform"].enum_items
        ]
        else "Filmic"
    )
    scene.render.image_settings.file_format = "PNG"
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    scene.render.filepath = str(out.resolve())
    bpy.ops.render.render(write_still=True)
    return {"device": device, "objects": len(model.instances)}
