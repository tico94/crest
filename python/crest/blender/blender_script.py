"""Blender side of `crest render`.

Run by Blender 4.2 LTS in background mode (verified version: 4.2.5 LTS):

    blender --background --factory-startup --python-exit-code 1 --python blender_script.py -- \\
        --scene scene.json --out render.png --result result.json [--dump dump.json] [--save-blend f.blend]
        [--device auto|cpu] [--no-render]

or by a Python 3.11 interpreter with the `bpy==4.2.*` module (same arguments after `--`).

The script builds the scene of `scene.json` (written by `crest.blender.scene`) procedurally, with no
template `.blend`: tubes swept along polylines with rotation-minimizing frames, disks, tendons, base
plate, markers, stems, materials, lights, backdrop, camera; it renders with Cycles (fixed seed) or
EEVEE, and writes a result file with the Blender version, the device, and timings. `--dump` writes
the built geometry (ring centroids, color attributes, object transforms, camera projections) for
the headless tests. It depends only on bpy, mathutils, numpy, and the standard library; the
geometry functions above `main` import without bpy, so the tests can call them directly.
"""

from __future__ import annotations

import json
import math
import os
import sys
import time

import numpy as np

VERIFIED_VERSION = (4, 2, 5)
VERIFIED_LABEL = "4.2.5 LTS"


# --- geometry (no bpy) ------------------------------------------------------------------------------

def srgb_to_linear(c):
    c = np.asarray(c, dtype=float)
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


def rotation_minimizing_frames(P, first_normal=None):
    """Same as crest.blender.scene.rotation_minimizing_frames (double reflection, Wang et al. 2008)."""
    P = np.asarray(P, dtype=float)
    n = len(P)
    T = np.zeros_like(P)
    T[1:-1] = P[2:] - P[:-2]
    T[0] = P[1] - P[0]
    T[-1] = P[-1] - P[-2]
    T /= np.linalg.norm(T, axis=1)[:, None]
    N = np.zeros_like(P)
    if first_normal is None:
        a = np.array([1.0, 0.0, 0.0]) if abs(T[0, 0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    else:
        a = np.asarray(first_normal, dtype=float)
    N[0] = a - (a @ T[0]) * T[0]
    N[0] /= np.linalg.norm(N[0])
    for i in range(n - 1):
        v1 = P[i + 1] - P[i]
        c1 = v1 @ v1
        if c1 < 1e-30:
            N[i + 1] = N[i]
            continue
        rL = N[i] - (2.0 / c1) * (v1 @ N[i]) * v1
        tL = T[i] - (2.0 / c1) * (v1 @ T[i]) * v1
        v2 = T[i + 1] - tL
        c2 = v2 @ v2
        N[i + 1] = rL if c2 < 1e-30 else rL - (2.0 / c2) * (v2 @ rL) * v2
        N[i + 1] -= (N[i + 1] @ T[i + 1]) * T[i + 1]
        N[i + 1] /= np.linalg.norm(N[i + 1])
    return T, N


def tube_geometry(P, radius, segments):
    """Vertices (n * segments, 3) of circles of the given radius around each point, in the plane normal
    to the tangent, and faces: quads between consecutive rings, then one n-gon cap at each end.
    Returns (verts, quads (m, 4) int array, caps list of index arrays). Ring i occupies vertices
    i * segments .. (i + 1) * segments - 1, so the ring centroid is P[i]."""
    P = np.asarray(P, dtype=float)
    T, N = rotation_minimizing_frames(P)
    B = np.cross(T, N)
    ang = np.linspace(0.0, 2.0 * np.pi, segments, endpoint=False)
    c, s = np.cos(ang), np.sin(ang)
    r = np.broadcast_to(np.asarray(radius, dtype=float), (len(P),))
    V = P[:, None, :] + r[:, None, None] * (c[None, :, None] * N[:, None, :] + s[None, :, None] * B[:, None, :])
    n, K = len(P), segments
    i = np.arange(n - 1)[:, None]
    j = np.arange(K)[None, :]
    a = i * K + j
    b = i * K + (j + 1) % K
    quads = np.stack([a, b, b + K, a + K], axis=-1).reshape(-1, 4)
    caps = [np.arange(K)[::-1], (n - 1) * K + np.arange(K)]
    return V.reshape(-1, 3), quads, caps


def cylinder_geometry(radius, thickness, segments):
    """Disk as a closed cylinder centered at the origin with axis z: (verts, faces list)."""
    ang = np.linspace(0.0, 2.0 * np.pi, segments, endpoint=False)
    ring = np.column_stack([radius * np.cos(ang), radius * np.sin(ang), np.zeros(segments)])
    lo = ring + [0.0, 0.0, -thickness / 2.0]
    hi = ring + [0.0, 0.0, thickness / 2.0]
    V = np.vstack([lo, hi])
    K = segments
    faces = [[k, (k + 1) % K, K + (k + 1) % K, K + k] for k in range(K)]
    faces.append(list(range(K))[::-1])
    faces.append(list(range(K, 2 * K)))
    return V, faces


def box_geometry(sx, sy, sz):
    x, y, z = sx / 2.0, sy / 2.0, sz
    V = np.array([[-x, -y, -z], [x, -y, -z], [x, y, -z], [-x, y, -z], [-x, -y, 0], [x, -y, 0], [x, y, 0], [-x, y, 0]])
    F = [[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]]
    return V, F


def sweep_backdrop(center, cam_forward, cam_right, floor_z, extent, wall=True):
    """Seamless backdrop: a floor that bends up into a wall behind the scene (as seen by the camera)."""
    h = np.array([cam_forward[0], cam_forward[1], 0.0])
    h = h / max(np.linalg.norm(h), 1e-12)
    r = np.asarray(cam_right, dtype=float)
    E = extent
    A, B, Rc, H, W = 4.0 * E, 0.8 * E, 1.2 * E, 4.0 * E, 6.0 * E
    prof = [(-A, 0.0), (B, 0.0)]
    if wall:
        for t in np.linspace(0.0, np.pi / 2.0, 13)[1:]:
            prof.append((B + Rc * math.sin(t), Rc * (1.0 - math.cos(t))))
        prof.append((B + Rc, H))
    c0 = np.array([center[0], center[1], floor_z])
    rows = []
    for (u, z) in prof:
        base = c0 + u * h + np.array([0.0, 0.0, z])
        rows.append([base - W * r, base + W * r])
    V = np.array([p for row in rows for p in row])
    F = [[2 * i, 2 * i + 1, 2 * i + 3, 2 * i + 2] for i in range(len(rows) - 1)]
    return V, F


# --- Blender ----------------------------------------------------------------------------------------

def _args(argv):
    import argparse
    p = argparse.ArgumentParser(prog="crest blender_script")
    p.add_argument("--scene", required=True)
    p.add_argument("--out")
    p.add_argument("--result")
    p.add_argument("--dump")
    p.add_argument("--save-blend")
    p.add_argument("--device", default="auto", choices=["auto", "cpu"])
    p.add_argument("--no-render", action="store_true")
    return p.parse_args(argv)


class Builder:
    def __init__(self, scene):
        import bpy
        self.bpy = bpy
        self.S = scene
        self.warnings = []
        self.materials = {}
        self.meshes = {}
        self.objects = []          # (object, kind, info)

    # meshes and objects
    def mesh(self, name, V, quads=None, faces=None):
        bpy = self.bpy
        me = bpy.data.meshes.new(name)
        V = np.asarray(V, dtype=np.float64)
        polys = []
        if quads is not None:
            polys.extend(quads.tolist())
        if faces is not None:
            polys.extend([list(map(int, f)) for f in faces])
        me.from_pydata(V.tolist(), [], polys)
        me.update()
        for p in me.polygons:
            p.use_smooth = True
        return me

    def link(self, name, me, kind, coll, info=None):
        bpy = self.bpy
        ob = bpy.data.objects.new(name, me)
        coll.objects.link(ob)
        ob["crest_kind"] = kind
        self.objects.append((ob, kind, info or {}))
        return ob

    def collection(self, name):
        bpy = self.bpy
        c = bpy.data.collections.new(name)
        bpy.context.scene.collection.children.link(c)
        return c

    # materials
    def principled(self, name, color, roughness=0.4, metallic=0.0, alpha=1.0, attribute=None, emission=0.0,
                   specular=None):
        bpy = self.bpy
        key = (name, tuple(np.round(color, 6)) if color is not None else None, roughness, metallic, alpha, attribute)
        if key in self.materials:
            return self.materials[key]
        m = bpy.data.materials.new(name)
        m.use_nodes = True
        nt = m.node_tree
        bsdf = nt.nodes.get("Principled BSDF")
        bsdf.inputs["Roughness"].default_value = roughness
        bsdf.inputs["Metallic"].default_value = metallic
        if specular is not None:
            bsdf.inputs["Specular IOR Level"].default_value = specular
        if color is not None:
            lin = srgb_to_linear(color)
            bsdf.inputs["Base Color"].default_value = (lin[0], lin[1], lin[2], 1.0)
        if attribute:
            attr = nt.nodes.new("ShaderNodeVertexColor")
            attr.layer_name = attribute
            nt.links.new(attr.outputs["Color"], bsdf.inputs["Base Color"])
            if emission > 0.0:
                nt.links.new(attr.outputs["Color"], bsdf.inputs["Emission Color"])
                bsdf.inputs["Emission Strength"].default_value = emission
        if alpha < 1.0:
            bsdf.inputs["Alpha"].default_value = alpha
            try:
                m.surface_render_method = "BLENDED"       # EEVEE Next (4.2)
            except (AttributeError, TypeError):
                pass
            try:
                m.use_transparency_overlap = True
            except AttributeError:
                pass
        self.materials[key] = m
        return m

    def color_attribute(self, me, values, domain):
        """values: (n_vertices, 3) for POINT, (n_loops, 3) for CORNER; sRGB in, linear stored."""
        lin = srgb_to_linear(values)
        rgba = np.concatenate([lin, np.ones((len(lin), 1))], axis=1).astype(np.float32)
        a = me.color_attributes.new(name="crest_color", type="FLOAT_COLOR", domain=domain)
        a.data.foreach_set("color", rgba.ravel())
        me.color_attributes.active_color = a
        try:
            me.color_attributes.render_color_index = me.color_attributes.find("crest_color")
        except AttributeError:
            pass

    def tube(self, name, P, radius, segments, kind, coll, material, vertex_color=None, segment_color=None,
             domain="POINT", info=None):
        V, quads, caps = tube_geometry(P, radius, segments)
        me = self.mesh(name, V, quads=quads, faces=caps)
        n = len(P)
        if vertex_color is not None and domain == "POINT":
            vc = np.repeat(np.asarray(vertex_color, dtype=float), segments, axis=0)
            self.color_attribute(me, vc, "POINT")
        elif segment_color is not None and domain == "CORNER":
            seg = np.asarray(segment_color, dtype=float)
            # polygons: (n - 1) * segments quads (segment i = quad // segments), then the two caps
            loops = []
            for pi_ in range(len(me.polygons)):
                if pi_ < (n - 1) * segments:
                    c = seg[pi_ // segments]
                elif pi_ == (n - 1) * segments:
                    c = seg[0]
                else:
                    c = seg[-1]
                loops.extend([c] * me.polygons[pi_].loop_total)
            self.color_attribute(me, np.asarray(loops), "CORNER")
        me.materials.append(material)
        ob = self.link(name, me, kind, coll, dict(info or {}, segments=segments, n_points=n))
        return ob

    # scene parts
    def build(self):
        bpy, S = self.bpy, self.S
        O = S["objects"]
        rs = S["render"]
        segs = int(rs["tube_segments"])
        vis = S["visual"]
        ghost = float(vis.get("gt_alpha", 1.0))
        c_gt = self.collection("crest_gt")
        c_est = self.collection("crest_estimate")
        c_stage = self.collection("crest_staging")

        m_bb = self.principled("crest_gt_backbone", (0.42, 0.42, 0.44), roughness=0.3, metallic=0.6, alpha=ghost)
        m_disk = self.principled("crest_disk", (0.62, 0.68, 0.76), roughness=0.3,
                                 alpha=min(ghost, float(vis.get("disk_alpha", 1.0))))
        m_tendon = self.principled("crest_tendon", tuple(rs.get("tendon_color", (0.08, 0.08, 0.09))), roughness=0.5,
                                   alpha=ghost)
        m_plate = self.principled("crest_base_plate", (0.55, 0.55, 0.56), roughness=0.5, metallic=0.3)
        m_mark = self.principled("crest_marker", (0.1, 0.1, 0.1), roughness=0.35)
        m_dot = self.principled("crest_gt_disk_center", (0.5, 0.5, 0.5), roughness=0.4, alpha=ghost)
        m_est = self.principled("crest_estimate", None, roughness=0.35, attribute="crest_color",
                                emission=float(rs.get("estimate_emission", 0.0)))

        for o in O["gt_backbones"]:
            name = f"crest_gt_p{o['panel']}_r{o['run_id']}"
            self.tube(name, o["points"], o["radius"], segs, "gt_backbone", c_gt, m_bb, info=o)
        for o in O["tendons"]:
            name = f"crest_tendon_p{o['panel']}_r{o['run_id']}_m{o['m']}"
            self.tube(name, o["points"], o["radius"], max(8, segs // 2), "tendon", c_gt, m_tendon, info=o)
        dk = {}
        for o in O["disks"]:
            key = (o["outer_radius"], o["thickness"])
            if key not in dk:
                V, F = cylinder_geometry(o["outer_radius"], o["thickness"], int(rs["disk_segments"]))
                me = self.mesh("crest_disk_mesh", V, faces=F)
                for p in me.polygons:
                    p.use_smooth = False
                me.materials.append(m_disk)
                dk[key] = me
            ob = self.link(f"crest_disk_p{o['panel']}_r{o['run_id']}_k{o['k']}", dk[key], "disk", c_gt, o)
            self._place(ob, o["center"], o["rotation"])
        for o in O["base_plates"]:
            V, F = box_geometry(o["size"], o["size"], o["thickness"])
            me = self.mesh(f"crest_base_plate_p{o['panel']}", V, faces=F)
            for p in me.polygons:
                p.use_smooth = False
            me.materials.append(m_plate)
            ob = self.link(f"crest_base_plate_p{o['panel']}", me, "base_plate", c_stage, o)
            ob.location = o["center"]
        sph = {}

        def sphere(radius, mat):
            key = (radius, mat.name)
            if key not in sph:
                import bmesh
                me = bpy.data.meshes.new("crest_sphere")
                bm = bmesh.new()
                bmesh.ops.create_uvsphere(bm, u_segments=24, v_segments=12, radius=radius)
                bm.to_mesh(me); bm.free()
                for p in me.polygons:
                    p.use_smooth = True
                me.materials.append(mat)
                sph[key] = me
            return sph[key]

        for i, o in enumerate(O["spline_points"]):
            for j, c in enumerate(o["points"]):
                ob = self.link(f"crest_gt_disk_center_p{o['panel']}_r{o['run_id']}_{j}", sphere(o["radius"], m_dot),
                               "gt_disk_center", c_gt, {"run_id": o["run_id"]})
                ob.location = c
        for i, o in enumerate(O["markers"]):
            mm = self.principled("crest_marker", o["color"], roughness=0.35) if "color" in o else m_mark
            ob = self.link(f"crest_marker_p{o['panel']}_r{o['run_id']}_{i}", sphere(o["radius"], mm), "marker",
                           c_gt, o)
            ob.location = o["center"]
        for i, o in enumerate(O["stems"]):
            mat = self.principled(f"crest_stem_{o['kind']}", o["color"], roughness=0.35)
            P = np.array([o["start"], o["end"]])
            self.tube(f"crest_stem_{o['kind']}_p{o['panel']}_r{o['run_id']}_{i}", P, o["radius"], 12, "stem", c_gt, mat,
                      info=o)
            ob = self.link(f"crest_stem_tip_{i}", sphere(o["radius"] * 2.2, mat), "stem_tip", c_gt, o)
            ob.location = o["end"]
        domain = "POINT" if S["coloring"]["mode"] == "continuous" else "CORNER"
        for o in O["estimates"]:
            name = f"crest_est_p{o['panel']}_r{o['run_id']}_{o['method']}"
            self.tube(name, o["points"], o["radius"], segs, "estimate", c_est, m_est, vertex_color=o["vertex_color"],
                      segment_color=o["segment_color"], domain=domain, info=o)
        self.stage(c_stage)

    def _place(self, ob, center, rot_rows):
        from mathutils import Matrix
        R = np.asarray(rot_rows, dtype=float)
        M = Matrix(((R[0, 0], R[0, 1], R[0, 2], center[0]), (R[1, 0], R[1, 1], R[1, 2], center[1]),
                    (R[2, 0], R[2, 1], R[2, 2], center[2]), (0.0, 0.0, 0.0, 1.0)))
        ob.matrix_world = M

    def stage(self, coll):
        bpy, S = self.bpy, self.S
        from mathutils import Matrix
        sc = bpy.context.scene
        cam = S["camera"]
        L = S["lighting"]
        preset = L["preset"]
        R = np.asarray(cam["rotation"], dtype=float)
        loc = cam["location"]
        cd = bpy.data.cameras.new("crest_camera")
        cd.type = "ORTHO" if cam["projection"] == "ortho" else "PERSP"
        cd.sensor_fit = "AUTO"
        cd.sensor_width = cam["sensor_width"]
        if cam["projection"] == "ortho":
            cd.ortho_scale = cam["ortho_scale"]
        else:
            cd.lens = cam["lens"]
        cd.clip_start, cd.clip_end = cam["clip_start"], cam["clip_end"]
        co = bpy.data.objects.new("crest_camera", cd)
        coll.objects.link(co)
        co.matrix_world = Matrix(((R[0, 0], R[0, 1], R[0, 2], loc[0]), (R[1, 0], R[1, 1], R[1, 2], loc[1]),
                                  (R[2, 0], R[2, 1], R[2, 2], loc[2]), (0.0, 0.0, 0.0, 1.0)))
        sc.camera = co
        fwd, right = -R[:, 2], R[:, 0]
        E = max(L["extent"], 1e-3)
        ctr = np.asarray(L["center"], dtype=float)
        # three area lights placed relative to the camera direction; power scales with distance^2
        D = 2.5 * E
        az_cam = math.atan2(-fwd[1], -fwd[0])
        spec = {"paper": [(40, 50, 1.0, 1.0), (-70, 25, 0.35, 1.0), (180, 55, 0.6, 1.0)],
                "studio": [(45, 45, 1.0, 1.0), (-80, 20, 0.25, 1.0), (170, 60, 0.9, 1.0)],
                "dark": [(50, 40, 0.8, 1.0), (-90, 15, 0.12, 1.0), (175, 45, 1.4, 1.0)]}[preset]
        for i, (daz, el, rel, size) in enumerate(spec):
            a = az_cam + math.radians(daz)
            e = math.radians(el)
            p = ctr + D * np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
            ld = bpy.data.lights.new(f"crest_light_{i}", "AREA")
            ld.shape = "DISK"
            ld.size = size * E
            ld.energy = rel * float(L.get("power", 12.0)) * D * D
            lo = bpy.data.objects.new(f"crest_light_{i}", ld)
            coll.objects.link(lo)
            lo.location = p
            z = (p - ctr) / np.linalg.norm(p - ctr)              # area lights emit along their -z
            x = np.cross([0.0, 0.0, 1.0], z)
            x = x / np.linalg.norm(x) if np.linalg.norm(x) > 1e-9 else np.array([1.0, 0.0, 0.0])
            y = np.cross(z, x)
            lo.matrix_world = Matrix(((x[0], y[0], z[0], p[0]), (x[1], y[1], z[1], p[1]), (x[2], y[2], z[2], p[2]),
                                      (0.0, 0.0, 0.0, 1.0)))
        # world
        w = bpy.data.worlds.new("crest_world")
        sc.world = w
        w.use_nodes = True
        bg = w.node_tree.nodes.get("Background")
        col, strength = {"paper": ((1.0, 1.0, 1.0), 0.35), "studio": ((0.55, 0.57, 0.6), 0.35),
                         "dark": ((0.01, 0.011, 0.013), 1.0)}[preset]
        lin = srgb_to_linear(col)
        bg.inputs["Color"].default_value = (lin[0], lin[1], lin[2], 1.0)
        bg.inputs["Strength"].default_value = strength
        if L.get("hdri"):
            env = w.node_tree.nodes.new("ShaderNodeTexEnvironment")
            env.image = bpy.data.images.load(L["hdri"])
            w.node_tree.links.new(env.outputs["Color"], bg.inputs["Color"])
            bg.inputs["Strength"].default_value = 1.0
        # backdrop
        bcol = {"paper": (0.93, 0.93, 0.92), "studio": (0.42, 0.43, 0.45), "dark": (0.006, 0.006, 0.007)}[preset]
        V, F = sweep_backdrop(ctr, fwd, right, L["floor_z"], E, wall=True)
        me = self.mesh("crest_backdrop", V, faces=F)
        me.materials.append(self.principled("crest_backdrop", bcol, roughness=0.9, specular=0.0))   # diffuse only
        ob = self.link("crest_backdrop", me, "backdrop", coll)
        if S["render"]["transparent"]:
            ob.is_shadow_catcher = True

    def render_settings(self, device_choice):
        bpy, S = self.bpy, self.S
        sc = bpy.context.scene
        rs = S["render"]
        sc.render.resolution_x, sc.render.resolution_y = rs["resolution"]
        sc.render.resolution_percentage = 100
        sc.render.film_transparent = bool(rs["transparent"])
        sc.render.image_settings.file_format = "PNG"
        sc.render.image_settings.color_mode = "RGBA" if rs["transparent"] else "RGB"
        sc.render.image_settings.color_depth = "8"
        try:
            sc.view_settings.view_transform = rs["view_transform"]
        except TypeError:
            self.warnings.append(f"view transform {rs['view_transform']!r} not available; using {sc.view_settings.view_transform}")
        try:
            sc.view_settings.look = rs.get("look", "None")
        except TypeError:
            pass
        device = "CPU"
        if rs["engine"] == "eevee":
            sc.render.engine = "BLENDER_EEVEE_NEXT"
            sc.eevee.taa_render_samples = int(rs["samples"])
            device = "GPU (EEVEE)"
        else:
            sc.render.engine = "CYCLES"
            cy = sc.cycles
            cy.samples = int(rs["samples"])
            cy.seed = int(rs["seed"])
            cy.use_animated_seed = False
            cy.use_denoising = bool(rs["denoise"])
            try:
                cy.denoiser = "OPENIMAGEDENOISE"
            except TypeError:
                pass
            if device_choice == "auto":
                device = self._gpu()
            cy.device = "GPU" if device != "CPU" else "CPU"
            if device == "CPU" and device_choice == "auto":
                self.warnings.append("no GPU device available to Cycles; rendering on the CPU")
        return device

    def _gpu(self):
        bpy = self.bpy
        try:
            prefs = bpy.context.preferences.addons["cycles"].preferences
        except KeyError:
            return "CPU"
        order = ["METAL"] if sys.platform == "darwin" else ["OPTIX", "CUDA", "HIP", "ONEAPI"]
        for t in order:
            try:
                prefs.compute_device_type = t
            except TypeError:
                continue
            try:
                prefs.refresh_devices()
            except AttributeError:
                prefs.get_devices()
            devs = [d for d in prefs.devices if d.type == t]
            if devs:
                for d in prefs.devices:
                    d.use = d.type == t
                return f"{t}: " + ", ".join(d.name for d in devs)
        return "CPU"

    def dump(self, path):
        """Built geometry for the headless tests."""
        from bpy_extras.object_utils import world_to_camera_view
        from mathutils import Vector
        bpy = self.bpy
        sc = bpy.context.scene
        out = {"objects": [], "camera": {}}
        for ob, kind, info in self.objects:
            me = ob.data
            n = len(me.vertices)
            V = np.zeros(n * 3, dtype=np.float32)
            me.vertices.foreach_get("co", V)
            V = V.reshape(-1, 3).astype(float)
            M = np.array(ob.matrix_world)
            Vw = V @ M[:3, :3].T + M[:3, 3]
            ent = {"name": ob.name, "kind": kind, "n_vertices": n, "n_polygons": len(me.polygons),
                   "matrix_world": M.tolist(), "materials": [m.name for m in me.materials]}
            if kind in ("estimate", "gt_backbone", "tendon", "stem"):
                K = info["segments"]
                rings = Vw.reshape(info["n_points"], K, 3)
                ent["ring_centroids"] = rings.mean(axis=1).tolist()
                ent["ring_radius"] = np.linalg.norm(rings - rings.mean(axis=1)[:, None, :], axis=2).mean(axis=1).tolist()
                a = me.color_attributes.get("crest_color")
                if a is not None:
                    C = np.zeros(len(a.data) * 4, dtype=np.float32)
                    a.data.foreach_get("color", C)
                    C = C.reshape(-1, 4)[:, :3].astype(float)
                    ent["color_domain"] = a.domain
                    if a.domain == "POINT":
                        ent["ring_colors_linear"] = C.reshape(info["n_points"], K, 3)[:, 0, :].tolist()
                    else:
                        firsts = [me.polygons[i].loop_start for i in range((info["n_points"] - 1) * K)]
                        ent["segment_colors_linear"] = C[firsts][::K].tolist()
            if kind == "estimate":
                pts = np.asarray(info["points"])[:: max(1, len(info["points"]) // 7)]
                ent["camera_view"] = [list(world_to_camera_view(sc, sc.camera, Vector(p))) for p in pts]
            if kind == "estimate":
                ent["panel"], ent["run_id"], ent["method"] = info["panel"], info["run_id"], info["method"]
            out["objects"].append(ent)
        cam = sc.camera
        out["camera"] = {"type": cam.data.type, "matrix_world": [list(r) for r in cam.matrix_world],
                         "ortho_scale": cam.data.ortho_scale, "lens": cam.data.lens,
                         "resolution": [sc.render.resolution_x, sc.render.resolution_y]}
        with open(path, "w") as f:
            json.dump(out, f)


def main(argv=None):
    import bpy
    if argv is None:
        argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    a = _args(argv)
    t0 = time.time()
    version = tuple(bpy.app.version)
    warnings = []
    if version[:2] != (4, 2):
        warnings.append(f"Blender {bpy.app.version_string} is untested; the crest render script is verified with "
                        f"Blender {VERIFIED_LABEL} (5.x has breaking Python API changes)")
    elif version != VERIFIED_VERSION:
        warnings.append(f"Blender {bpy.app.version_string}: the 4.2 LTS series is supported, verified with {VERIFIED_LABEL}")
    for w in warnings:
        print("crest render warning:", w)
    with open(a.scene) as f:
        S = json.load(f)
    if S.get("schema") != "crest/scene/v1":
        raise SystemExit(f"{a.scene}: not a crest/scene/v1 file")
    bpy.ops.wm.read_factory_settings(use_empty=True)
    b = Builder(S)
    b.build()
    device = b.render_settings(a.device)
    t_build = time.time() - t0
    if a.dump:
        b.dump(a.dump)
    t_render = None
    if a.out and not a.no_render:
        sc = bpy.context.scene
        sc.render.filepath = os.path.abspath(a.out)
        t1 = time.time()
        bpy.ops.render.render(write_still=True)
        t_render = time.time() - t1
    if a.save_blend:
        bpy.ops.wm.save_as_mainfile(filepath=os.path.abspath(a.save_blend))
    res = {"schema": "crest/render-result/v1", "blender_version": bpy.app.version_string,
           "blender_version_tuple": list(version), "verified_version": VERIFIED_LABEL,
           "version_verified": version == VERIFIED_VERSION, "warnings": warnings + b.warnings,
           "engine": S["render"]["engine"], "device": device, "samples": S["render"]["samples"],
           "seed": S["render"]["seed"], "resolution": S["render"]["resolution"], "image": a.out,
           "build_seconds": round(t_build, 3), "render_seconds": None if t_render is None else round(t_render, 3),
           "n_objects": len(b.objects), "blend": a.save_blend}
    for w in b.warnings:
        print("crest render warning:", w)
    if a.result:
        with open(a.result, "w") as f:
            json.dump(res, f, indent=1)
    print("crest render: done", json.dumps({k: res[k] for k in ("blender_version", "device", "render_seconds")}))
    return res


if __name__ == "__main__":
    main()
