"""Render a Yuki stage 1.5 replay in Blender 5.3 Cycles from MuJoCo transforms."""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import bpy
from mathutils import Quaternion, Vector


def material(name, color, roughness=0.32, metallic=0.0, emission=0.0):
    mat = bpy.data.materials.new(name)
    mat.diffuse_color = (*color, 1)
    mat.use_nodes = True
    shader = mat.node_tree.nodes.get("Principled BSDF")
    shader.inputs["Base Color"].default_value = (*color, 1)
    shader.inputs["Roughness"].default_value = roughness
    shader.inputs["Metallic"].default_value = metallic
    shader.inputs["Emission Color"].default_value = (*color, 1)
    shader.inputs["Emission Strength"].default_value = emission
    return mat


def glass_material():
    mat = bpy.data.materials.new("Laminated viewing glass")
    mat.use_nodes = True
    tree = mat.node_tree
    out = tree.nodes.get("Material Output")
    transparent = tree.nodes.new("ShaderNodeBsdfTransparent")
    transparent.inputs[0].default_value = (0.87, 0.97, 0.99, 1)
    reflection = tree.nodes.new("ShaderNodeBsdfGlossy")
    reflection.inputs["Roughness"].default_value = 0.09
    fresnel = tree.nodes.new("ShaderNodeFresnel")
    fresnel.inputs["IOR"].default_value = 1.30
    mix = tree.nodes.new("ShaderNodeMixShader")
    for shader, index in ((fresnel, 0), (transparent, 1), (reflection, 2)):
        tree.links.new(shader.outputs[0], mix.inputs[index])
    tree.links.new(mix.outputs[0], out.inputs["Surface"])
    return mat


def display_material(name, color):
    mat = bpy.data.materials.new(name)
    tree = mat.node_tree
    emission = tree.nodes.new("ShaderNodeEmission")
    emission.inputs["Color"].default_value = (*color, 1)
    tree.links.new(emission.outputs[0], tree.nodes.get("Material Output").inputs["Surface"])
    return mat


def finish(obj, name, mat, parent, bevel=0.0):
    obj.name = name
    if mat is not None:
        obj.data.materials.append(mat)
    obj.parent = parent
    if bevel:
        mod = obj.modifiers.new("Edge radius", "BEVEL")
        mod.width, mod.segments = bevel, 3
        obj.modifiers.new("Face normals", "WEIGHTED_NORMAL")
    return obj


def mesh_object(name, vertices, faces, location, mat, parent, bevel):
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(vertices, [], faces)
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    obj.location = location
    return finish(obj, name, mat, parent, bevel)


def box(name, location, size, mat, *, bevel=0.0, parent=None):
    x, y, z = (v / 2 for v in size)
    vertices = [(-x, -y, -z), (x, -y, -z), (x, y, -z), (-x, y, -z),
                (-x, -y, z), (x, -y, z), (x, y, z), (-x, y, z)]
    faces = [(3, 2, 1, 0), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
    return mesh_object(name, vertices, faces, location, mat, parent, bevel)


def cylinder(name, location, radius, depth, mat, *, axis_y=False, parent=None):
    count = 32
    ring = [(radius * math.cos(i * math.tau / count), radius * math.sin(i * math.tau / count))
            for i in range(count)]
    vertices = [(x, y, z) for z in (-depth / 2, depth / 2) for x, y in ring]
    faces = [tuple(reversed(range(count))), tuple(range(count, 2 * count))]
    for i in range(count):
        next_i = (i + 1) % count
        faces.append((i, next_i, count + next_i, count + i))
    obj = mesh_object(name, vertices, faces, location, mat, parent, min(depth / 9, 0.004))
    if axis_y:
        obj.rotation_euler.x = math.pi / 2
    for face in obj.data.polygons:
        face.use_smooth = len(face.vertices) == 4
    return obj


def anchor(name):
    obj = bpy.data.objects.new(name, None)
    bpy.context.collection.objects.link(obj)
    obj.rotation_mode = "QUATERNION"
    return obj


def text(name, content, position, size, mat, *, parent=None, rotation=(0, 0, 0)):
    data = bpy.data.curves.new(name, "FONT")
    data.body, data.size, data.space_character = content, size, 1.12
    obj = bpy.data.objects.new(name, data)
    bpy.context.collection.objects.link(obj)
    obj.parent, obj.location, obj.rotation_euler = parent, position, rotation
    obj.data.materials.append(mat)
    return obj


def line(name, points, radius, mat):
    curve = bpy.data.curves.new(name, "CURVE")
    curve.dimensions, curve.resolution_u, curve.bevel_depth = "3D", 1, radius
    curve.bevel_resolution = 1
    spline = curve.splines.new("POLY")
    spline.points.add(len(points) - 1)
    for point, xyz in zip(spline.points, points):
        point.co = (*xyz, 1)
    obj = bpy.data.objects.new(name, curve)
    bpy.context.collection.objects.link(obj)
    obj.data.materials.append(mat)
    return obj


def strip(name, a, b, width, mat):
    x, y = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
    length = math.dist(a, b)
    obj = box(name, (x, y, 0.008), (length, width, 0.007), mat)
    obj.rotation_euler.z = math.atan2(b[1] - a[1], b[0] - a[0])
    return obj


def dashed_route(name, nodes, points, mat):
    pieces = []
    for u, v in zip(nodes, nodes[1:]):
        a, b = Vector(points[u]), Vector(points[v])
        length = (b - a).length
        intervals = math.ceil(length / 0.44)
        for i in range(intervals):
            pieces.append(strip(name, a.lerp(b, i / intervals), b.lerp(a, 1 - (i + 0.55) / intervals),
                                0.043, mat))
    return pieces


def partition(name, spec, palette):
    x, y, z = spec["center_m"]
    hx, hy, hz = spec["half_size_m"]
    length, vertical = (2 * hx, False) if hx > hy else (2 * hy, True)
    count = max(1, round(length / 1.65))
    pitch = length / count

    def segment(label, along, height, size, mat, bevel=0):
        location = (x, y + along, height) if vertical else (x + along, y, height)
        dims = (size[1], size[0], size[2]) if vertical else size
        return box(f"{name} {label}", location, dims, mat, bevel=bevel)

    segment("sill", 0, 0.075, (length, 0.17, 0.15), palette["alloy"], 0.012)
    segment("cap", 0, 2 * hz - 0.035, (length, 0.11, 0.07), palette["alloy"], 0.007)
    segment("vision rail", 0, 0.92, (length, 0.064, 0.033), palette["alloy"])
    for i in range(count):
        offset = -length / 2 + (i + 0.5) * pitch
        segment("glass", offset, z + 0.062, (pitch - 0.056, 0.014, 2 * hz - 0.20), palette["glass"])
        segment("mullion", offset - pitch / 2, z, (0.055, 0.090, 2 * hz), palette["alloy"], 0.006)
    segment("end mullion", length / 2, z, (0.055, 0.090, 2 * hz), palette["alloy"], 0.006)


def tool_module(x, y, number, palette):
    snow, alloy, dark = (palette[k] for k in ("snow", "alloy", "navy"))
    box("Isolator plinth", (x, y, 0.09), (1.54, 0.85, 0.18), dark, bevel=0.028)
    box("Wafer process cabinet", (x, y, 0.77), (1.58, 0.94, 1.25), snow, bevel=0.055)
    box("Control face", (x - 0.48, y - 0.477, 1.12), (0.42, 0.028, 0.27), dark, bevel=0.027)
    box("Readout", (x - 0.48, y - 0.498, 1.15), (0.32, 0.013, 0.11), palette["ice"], bevel=0.008)
    box("Load port", (x + 0.31, y - 0.48, 0.86), (0.55, 0.09, 0.58), alloy, bevel=0.020)
    box("Load port window", (x + 0.31, y - 0.53, 0.86), (0.43, 0.017, 0.40), dark, bevel=0.019)
    for i in range(4):
        box("Wafer rack", (x + 0.31, y - 0.546, 0.73 + i * 0.074), (0.32, 0.012, 0.011), palette["ice"])
    box("Status header", (x, y - 0.482, 1.28), (1.40, 0.014, 0.025), palette["green"])
    text("Tool bay ID", f"WAFER  /  {number:02d}", (x - 0.67, y - 0.491, 0.44), 0.068, dark,
         rotation=(math.pi / 2, 0, 0))
    for dx in (-0.54, 0.54):
        cylinder("Service riser", (x + dx, y + 0.18, 1.55), 0.045, 0.35, alloy)


def environment(replay, palette):
    wet = replay["wet_zone"]
    x, y, _ = wet["center_m"]
    hx, hy, _ = wet["half_size_m"]
    box("Epoxy slab", (12, -1.5, -0.13), (36, 14, 0.25), palette["floor"], bevel=0.035)
    box("Spatial wet epoxy", (x, y, -0.002), (2 * hx, 2 * hy, 0.011), palette["wet"], bevel=0.003)
    for edge_y in (-hy, hy):
        strip("Wet outline", (x - hx, edge_y), (x + hx, edge_y), 0.026, palette["ice"])
    text("Wet floor stencil", "WET EPOXY  /  0.25", (x - hx + 0.18, hy + 0.16, 0.009), 0.14, palette["navy"])
    for along in range(-2, 28, 2):
        strip("Expansion seam", (along, -6.4), (along, 3.7), 0.009, palette["seam"])
    for side in (-1, 1):
        for start, end in ((-3, 2.8), (6.6, 27)):
            strip("Trunk edge stripe", (start, side * 1.49), (end, side * 1.49), 0.035, palette["seam"])
    for name, spec in replay["walls"].items():
        partition(name, spec, palette)
    for i, along in enumerate(range(-1, 28, 2)):
        tool_module(along, 2.62, i + 1, palette)
    for i, along in enumerate((10.25, 12, 13.75), start=21):
        tool_module(along, -2.26, i, palette)
    for along in (-1, 4, 9, 14, 19, 24, 28):
        box("Perimeter column", (along, 3.76, 1.58), (0.14, 0.14, 3.16), palette["alloy"], bevel=0.016)
        box("Ceiling light blade", (along, 2.6, 3.10), (1.55, 0.11, 0.095), palette["light"], bevel=0.014)
    box("Service gallery bulkhead", (12, 3.96, 1.48), (34, 0.13, 2.96), palette["snow"])
    box("Signal band", (12, 3.883, 2.63), (34, 0.016, 0.14), palette["seam"])
    points = replay["map"]["nodes_world_m"]
    for key in ("A1", "A2", "A3", "A4", "P1", "P2"):
        px, py = points[key]
        text("Map floor marker", key, (px - 0.20, py + 0.45, 0.012), 0.24, palette["navy"])
    gx, gy = points["A4"]
    for sx in (-1, 1):
        for sy in (-1, 1):
            x0, y0 = gx + sx * 0.59, gy + sy * 0.53
            strip("Dock corner", (x0, y0), (x0, y0 - sy * 0.25), 0.035, palette["green"])
            strip("Dock corner", (x0, y0), (x0 - sx * 0.25, y0), 0.035, palette["green"])
    return points


def robot(palette):
    body = anchor("MuJoCo chassis")
    tray = anchor("MuJoCo tray")
    snow, navy, ice = (palette[key] for key in ("snow", "navy", "ice"))
    box("Rounded Yuki shell", (0, 0, 0.0715), (0.58, 0.38, 0.075), snow, bevel=0.020, parent=body)
    box("Lower bumper", (0, 0, 0.0175), (0.56, 0.365, 0.033), navy, bevel=0.012, parent=body)
    cylinder("Tray pivot mount", (0, 0, 0.125), 0.065, 0.038, palette["alloy"], parent=body)
    box("Status light", (0.288, 0, 0.069), (0.010, 0.274, 0.018), ice, bevel=0.004, parent=body)
    for y in (-0.189, 0.189):
        box("Side light", (0.07, y, 0.083), (0.29, 0.010, 0.012), ice, bevel=0.003, parent=body)
    text("Yuki body wordmark", "YUKI", (-0.20, -0.192, 0.057), 0.033, navy, parent=body,
         rotation=(math.pi / 2, 0, 0))
    wheels = []
    for sign in (1, -1):
        wheel = anchor("MuJoCo driven wheel")
        wheel.parent = body
        wheel.location = (0, sign * 0.215, 0)
        cylinder("Tire", (0, 0, 0), 0.08, 0.052, navy, axis_y=True, parent=wheel)
        cylinder("Alloy hub", (0, sign * 0.027, 0), 0.055, 0.006, palette["alloy"], axis_y=True, parent=wheel)
        for i in range(6):
            a = i * math.tau / 6
            cylinder("Hub index", (0.038 * math.cos(a), sign * 0.031, 0.038 * math.sin(a)),
                     0.006, 0.006, ice if i == 0 else navy, axis_y=True, parent=wheel)
        wheels.append(wheel)
    for dx in (-0.23, 0.23):
        bpy.ops.mesh.primitive_uv_sphere_add(segments=12, ring_count=8, radius=0.028, location=(dx, 0, -0.05))
        finish(bpy.context.object, "Ball caster", palette["alloy"], body)
    cylinder("Tray pivot sleeve", (0, 0, 0.012), 0.054, 0.025, palette["alloy"], parent=tray)
    box("Floating tray", (0, 0, 0.035), (0.47, 0.36, 0.036), snow, bevel=0.013, parent=tray)
    box("Wafer cassette", (0, 0, 0.108), (0.30, 0.28, 0.11), palette["alloy"], bevel=0.018, parent=tray)
    box("Cassette glass", (0, -0.140, 0.115), (0.23, 0.007, 0.063), navy, bevel=0.008, parent=tray)
    for i in range(4):
        box("Wafer edge", (0, -0.146, 0.094 + 0.013 * i), (0.20, 0.006, 0.004), ice, parent=tray)
    cylinder("Silicon wafer", (0, 0, 0.166), 0.125, 0.008, palette["silicon"], parent=tray)
    return body, tray, wheels


def gate(replay, palette):
    obj = anchor("MuJoCo moving gate")
    hx, hy, hz = replay["obstacle_half_size_m"]
    box("Gate envelope", (0, 0, 0), (2 * hx, 2 * hy, 2 * hz), palette["snow"], bevel=0.038, parent=obj)
    box("Gate base", (0, 0, -hz + 0.08), (2 * hx, 2 * hy, 0.16), palette["navy"], bevel=0.030, parent=obj)
    box("Obstruction bar", (0, 0, 0.18), (2 * hx + 0.004, 2 * hy + 0.004, 0.10), palette["amber"],
        bevel=0.008, parent=obj)
    for y in (-hy + 0.10, hy - 0.10):
        cylinder("Warning column", (0, y, hz - 0.087), 0.067, 0.17, palette["amber"], parent=obj)
    return obj


def light(name, location, target, energy, size, color):
    data = bpy.data.lights.new(name, "AREA")
    data.energy, data.shape, data.size, data.color = energy, "DISK", size, color
    obj = bpy.data.objects.new(name, data)
    bpy.context.collection.objects.link(obj)
    obj.location = location
    obj.rotation_euler = (Vector(target) - obj.location).to_track_quat("-Z", "Y").to_euler()


def configure(args):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    preferences = bpy.context.preferences.addons["cycles"].preferences
    preferences.compute_device_type = args.device
    preferences.refresh_devices()
    active = []
    for device in preferences.devices:
        device.use = device.type == args.device and args.device_name.lower() in device.name.lower()
        if device.use:
            active.append((device.name, device.type, device.id))
    if not active:
        raise RuntimeError(f"no Cycles {args.device} GPU matches {args.device_name!r}")
    scene.cycles.device = "GPU"
    scene.cycles.samples = args.samples
    scene.cycles.use_adaptive_sampling = True
    scene.cycles.adaptive_threshold = 0.12
    scene.cycles.use_denoising = True
    scene.cycles.denoiser = "OPTIX" if args.device == "OPTIX" else "OPENIMAGEDENOISE"
    scene.cycles.max_bounces, scene.cycles.transparent_max_bounces = 5, 7
    scene.cycles.diffuse_bounces, scene.cycles.glossy_bounces = 2, 2
    scene.render.use_persistent_data = True
    scene.render.resolution_x, scene.render.resolution_y = args.width, args.height
    scene.render.resolution_percentage = 100
    scene.render.fps = args.fps
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGB"
    scene.render.image_settings.compression = 18
    scene.world = bpy.data.worlds.new("Cool service gallery ambient")
    scene.world.use_nodes = True
    scene.world.node_tree.nodes["Background"].inputs[0].default_value = (0.65, 0.76, 0.88, 1)
    scene.world.node_tree.nodes["Background"].inputs[1].default_value = 0.37
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.look = "AgX - Medium High Contrast"
    scene.view_settings.exposure = -0.30
    print(f"Cycles devices in use: {active}, Blender {bpy.app.version_string}, samples={args.samples}", flush=True)
    return scene, active


def hud(camera, palette):
    ink, white, ice = (palette[key] for key in ("hud_bg", "hud_white", "hud_ice"))
    # Dimensions are fractions of the horizontal image plane, at a fixed local depth.
    panel = box("Screen title backplate", (0, 0, -1.01), (1, 1, 0.001), ink, parent=camera)
    readout = box("Screen data backplate", (0, 0, -1.01), (1, 1, 0.001), ink, parent=camera)
    title = text("Film title", "YUKI  /  CLEANROOM RUN", (0, 0, -1.0), 1, white, parent=camera)
    subtitle = text("Film shot", "", (0, 0, -1.0), 1, ice, parent=camera)
    time_label = text("Simulation clock", "", (0, 0, -1.0), 1, white, parent=camera)
    status = text("Simulation route", "", (0, 0, -1.0), 1, ice, parent=camera)
    for obj in (panel, readout, title, subtitle, time_label, status):
        for ray in ("diffuse", "glossy", "transmission", "shadow", "volume_scatter"):
            setattr(obj, f"visible_{ray}", False)
    return panel, readout, title, subtitle, time_label, status


def edit_ranges(replay, fps, duration):
    replan = next(event for event in replay["events"] if event["kind"] == "replan")
    deployment = next(event for event in replay["events"] if event["kind"] == "deploy")
    arrival = replay["comparison"]["arrival_s"]
    if replan["action"] != "DETOUR" or arrival is None:
        raise ValueError("the film requires a completed detour trajectory")
    merge = next(visit["time_s"] for visit in replay["visits"] if visit["node"] == "A3")
    frames = replay["frames"]
    boundaries = (0, round((deployment["time_s"] - 0.15) * 60),
                  round((replan["time_s"] + 2.7) * 60), round(merge * 60), len(frames))
    cuts = tuple(round(duration * fraction * fps) for fraction in (0, .18, .38, .80, 1))
    ranges = []
    for shot, (start, end, first, stop) in enumerate(zip(cuts, cuts[1:], boundaries, boundaries[1:])):
        if end - start < 2 or stop <= first:
            raise ValueError("film duration or physics intervals are too short")
        ranges.append({"shot": shot, "output_start": start, "output_end_exclusive": end,
                       "source_start": first, "source_end_inclusive": stop - 1,
                       "source_seconds_per_video_second": (stop - 1 - first) / 60 * fps / (end - 1 - start)})
    return ranges, replan


class Film:
    def __init__(self, replay, args):
        self.replay, self.args = replay, args
        self.ranges, self.replan = edit_ranges(replay, args.fps, args.duration)
        self.scene, self.devices = configure(args)
        palette = {
            "floor": material("Satin white epoxy", (0.66, 0.76, 0.84), 0.24),
            "snow": material("Snow powder coat", (0.86, 0.92, 0.96), 0.30),
            "alloy": material("Brushed aluminum", (0.53, 0.65, 0.74), 0.32, 0.72),
            "navy": material("Blue graphite", (0.018, 0.043, 0.074), 0.44),
            "seam": material("Epoxy inset", (0.29, 0.43, 0.55), 0.47),
            "silicon": material("Silicon mirror", (0.30, 0.51, 0.66), 0.19, 0.82),
            "ice": material("Ice blue signal", (0.024, 0.47, 0.68), 0.25, 0.20, 0.73),
            "wet": material("Wet epoxy surface", (0.085, 0.53, 0.69), 0.10, 0.18),
            "amber": material("Amber gate beacons", (0.85, 0.125, 0.008), 0.30, 0.0, 0.62),
            "green": material("Pine green docking markers", (0.031, 0.40, 0.31), 0.40, 0.05, 0.26),
            "light": material("Luminaire diffuser", (0.67, 0.89, 1), 0.25, 0.0, 2.5),
            "glass": glass_material(),
            "hud_bg": display_material("HUD graphite", (0.008, 0.024, 0.046)),
            "hud_white": display_material("HUD white", (1.4, 1.5, 1.6)),
            "hud_ice": display_material("HUD ice", (0.44, 1.03, 1.42)),
        }
        self.points = environment(replay, palette)
        self.body, self.tray, self.wheels = robot(palette)
        self.gate = gate(replay, palette)
        self.direct = dashed_route("Direct plan", replay["initial"]["nodes"], self.points, palette["ice"])
        self.detour = dashed_route("Selected detour", self.replan["selected"]["nodes"], self.points, palette["ice"])
        a, b = (Vector(self.points[key]) for key in self.replan["edge"])
        self.closed = [strip("Closed edge stripe", a.lerp(b, 0.38), a.lerp(b, 0.62), 0.032, palette["amber"])]
        for dx in (-0.44, 0.44):
            x, y = a.lerp(b, 0.5)
            self.closed.append(strip("Gate exclusion mark", (x + dx, y - 0.65), (x + dx, y + 0.65),
                                     0.047, palette["amber"]))
        self.detected = next(e["time_s"] for e in replay["events"] if e["kind"] == "blockage_detected")
        self.trace_stride = 4
        self.trace = line("Sampled actual chassis path", [(*f["chassis"]["position_m"][:2], 0.015)
                          for f in replay["frames"][::self.trace_stride]], 0.012, palette["green"])
        self.trace.data.bevel_factor_mapping_end = "SEGMENTS"
        for along in range(-2, 31, 4):
            light("Diffuse ceiling panel", (along, -0.1, 5.2), (along, -1.8, 0), 470, 4.5, (0.86, 0.93, 1.0))
            light("Aisle fill panel", (along, -6.0, 3.4), (along, -1.8, 0), 220, 4.0, (0.98, 0.98, 1))
        data = bpy.data.cameras.new("Cleanroom prime")
        self.camera = bpy.data.objects.new("Replay camera", data)
        bpy.context.collection.objects.link(self.camera)
        self.scene.camera = self.camera
        self.display = hud(self.camera, palette)
        if args.font:
            font = bpy.data.fonts.load(str(args.font))
            for label in self.display[2:]:
                label.data.font = font

    def camera_pose(self, shot, frame):
        x, y, _ = frame["chassis"]["position_m"]
        if shot == 0:
            return (x + 1.65, -1.75, 1.22), (x + 0.55, -0.01, 0.23), 35
        if shot == 1:
            return (9.8, -7.35, 7.2), (8.9, -1.0, 0.2), 33
        if shot == 2:
            return (x + 2.15, y - 2.90, 5.35), (x + 0.57, y + 0.15, 0.10), 47
        return (x + 1.28, -1.50, 0.94), (x + 0.21, 0.04, 0.20), 36

    def stage(self, source, shot):
        frame = self.replay["frames"][source]
        for key, obj in (("chassis", self.body), ("tray", self.tray), ("obstacle", self.gate)):
            obj.location = frame[key]["position_m"]
            obj.rotation_quaternion = frame[key]["quaternion_wxyz"]
        for key, wheel in zip(("left", "right"), self.wheels):
            wheel.rotation_quaternion = Quaternion((0, 1, 0), frame["wheel_angles_rad"][key])
        seconds = frame["time_s"]
        rerouted = seconds >= self.replan["time_s"]
        for obj in self.direct:
            obj.hide_render = rerouted
        for obj in self.detour:
            obj.hide_render = not rerouted
        for obj in self.closed:
            obj.hide_render = seconds < self.detected
        fraction = source / ((len(self.replay["frames"]) - 1) // self.trace_stride * self.trace_stride)
        self.trace.data.bevel_factor_end = min(1.0, fraction)
        self.trace.hide_render = source == 0
        location, target, lens = self.camera_pose(shot, frame)
        self.camera.location, self.camera.data.lens = location, lens
        self.camera.rotation_euler = (Vector(target) - self.camera.location).to_track_quat("-Z", "Y").to_euler()
        self._update_hud(frame, shot, rerouted)

    def _update_hud(self, frame, shot, rerouted):
        panel, readout, title, subtitle, clock, status = self.display
        half_x = math.tan(self.camera.data.angle_x / 2)
        half_y = half_x * self.args.height / self.args.width
        panel.scale, readout.scale = (0.75 * half_x, 0.255 * half_y, 0.001), (1.92 * half_x, 0.15 * half_y, 0.001)
        panel.location = (-0.586 * half_x, 0.832 * half_y, -1.01)
        readout.location = (0, -0.89 * half_y, -1.01)
        for obj, x, y, size in ((title, -.925, .856, .050), (subtitle, -.925, .749, .041),
                                (clock, -.925, -.911, .042), (status, .20, -.911, .042)):
            obj.location = (x * half_x, y * half_y, -1.0)
            obj.data.size = size * half_x
        title.data.body = "YUKI  /  CLEANROOM RUN"
        subtitle.data.body = ("01   TRUNK APPROACH", "02   AISLE CLOSURE", "03   SERVICE BYPASS",
                              "04   DOCK ARRIVAL")[shot]
        w, x, y, z = frame["tray"]["quaternion_wxyz"]
        roll = math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x*x + y*y)))
        clock.data.body = f"SIM  {frame['time_s']:05.2f} s   |   {self.replay['controller']}   |   TRAY ROLL  {roll:+.2f} deg"
        if frame["time_s"] >= self.replay["comparison"]["arrival_s"]:
            status.data.body = "A4 REACHED  /  MEASURED"
        elif rerouted:
            status.data.body = "AUTO   A2 - P1 - P2 - A3 - A4"
        elif frame["time_s"] >= self.detected:
            status.data.body = "A2 - A3 CLOSED   /   HOLD AT A2"
        else:
            status.data.body = "AUTO   A1 - A2 - A3 - A4"
        if self.args.language == "zh":
            title.data.body = "YUKI  /  晶圆厂闭环演示"
            subtitle.data.body = ("主巷巡航", "巷道封闭", "支巷绕行", "抵达工位")[shot]
            clock.data.body = f"仿真  {frame['time_s']:05.2f} s  |  {self.replay['controller']}  |  托盘滚转  {roll:+.2f}°"
            status.data.body = status.data.body.replace("A4 REACHED  /  MEASURED", "实测抵达 A4").replace(
                "A2 - A3 CLOSED   /   HOLD AT A2", "A2 - A3 封闭  /  在 A2 停靠")

    def render_image(self, source, shot, path):
        self.stage(source, shot)
        self.scene.render.filepath = str(path)
        bpy.ops.render.render(write_still=True)

    def render(self):
        args = self.args
        total = self.ranges[-1]["output_end_exclusive"]
        manifest = {"blender": bpy.app.version_string, "devices": self.devices, "samples": args.samples,
                    "resolution": [args.width, args.height], "fps": args.fps, "edit": self.ranges}
        if args.mode in ("preview", "stills"):
            shots = [(1.30, 0, "01_trunk_cruise.png"),
                     (self.replan["time_s"] + 0.12, 1, "02_wet_zone_and_replan.png"),
                     (self.replay["comparison"]["arrival_s"] + 0.40, 3, "03_bypass_arrival.png")]
            manifest["stills"] = {}
            for seconds, shot, name in shots:
                source = round(seconds * 60)
                self.render_image(source, shot, args.output / name)
                manifest["stills"][name] = {"source_frame": source, "time_s": source / 60}
        else:
            stop = min(total, args.stop_frame if args.stop_frame is not None else total)
            if not 0 <= args.start_frame < stop:
                raise ValueError("render frame range must intersect the film")
            manifest["frames"] = total
            for cut in self.ranges:
                start, end = cut["output_start"], cut["output_end_exclusive"]
                for i in range(max(start, args.start_frame), min(stop, end)):
                    fraction = (i - start) / (end - 1 - start)
                    source = round(cut["source_start"] + fraction * (cut["source_end_inclusive"] - cut["source_start"]))
                    before = time.monotonic()
                    self.render_image(source, cut["shot"], args.output / f"frame_{i:04d}.png")
                    print(f"Film frame {i}/{total - 1} source={source} seconds={time.monotonic() - before:.2f}", flush=True)
        name = f"render_{args.mode}.json"
        if args.start_frame or args.stop_frame is not None:
            name = f"render_{args.mode}_{args.start_frame}_{args.stop_frame}.json"
        (args.output / name).write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trajectory", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--mode", choices=("preview", "stills", "frames"), default="frames")
    parser.add_argument("--device", choices=("OPTIX", "CUDA"), default="OPTIX")
    parser.add_argument("--device-name", default="", help="only use GPUs whose names contain this text")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--fps", type=int, choices=(30, 60), default=30)
    parser.add_argument("--duration", type=float, default=13.0)
    parser.add_argument("--samples", type=int, default=12)
    parser.add_argument("--language", choices=("en", "zh"), default="en")
    parser.add_argument("--font", type=Path, help="local CJK-capable font for Chinese HUD labels")
    parser.add_argument("--start-frame", type=int, default=0)
    parser.add_argument("--stop-frame", type=int)
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else [])
    if min(args.width, args.height, args.samples) <= 0 or not 10 <= args.duration <= 15:
        parser.error("use positive dimensions and sample count and 10–15 seconds of output")
    if args.language == "zh" and not args.font:
        parser.error("Chinese HUD labels require --font")
    replay = json.loads(args.trajectory.read_text(encoding="utf-8"))
    if replay["schema"] != "yuki.mujoco.planner-loop.v1" or replay["fps"] != 60:
        raise ValueError("expected a 60 fps stage 1.5 MuJoCo replay")
    args.output.mkdir(parents=True, exist_ok=True)
    Film(replay, args).render()


if __name__ == "__main__":
    main()
