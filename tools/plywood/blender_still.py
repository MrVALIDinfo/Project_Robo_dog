"""Один кадр GLB в Blender: blender -b --factory-startup -P blender_still.py -- scene.glb out.png"""
import bpy, math, sys
from mathutils import Vector

GLB, OUT = sys.argv[sys.argv.index('--') + 1:][:2]
sc = bpy.context.scene
for o in list(bpy.data.objects):
    bpy.data.objects.remove(o, do_unlink=True)
bpy.ops.import_scene.gltf(filepath=GLB)
meshes = [o for o in sc.objects if o.type == 'MESH']
for m in bpy.data.materials:
    b = m.node_tree.nodes.get('Principled BSDF') if m.use_nodes else None
    if b:
        b.inputs['Roughness'].default_value = 0.6
lo, hi = Vector((1e9,) * 3), Vector((-1e9,) * 3)
for o in meshes:
    for c in o.bound_box:
        w = o.matrix_world @ Vector(c); lo = Vector(map(min, lo, w)); hi = Vector(map(max, hi, w))
c, r = (lo + hi) / 2, (hi - lo).length / 2
cam = bpy.data.objects.new('cam', bpy.data.cameras.new('cam')); sc.collection.objects.link(cam); sc.camera = cam
cam.data.lens = 50
az, el = -0.75, 0.38
cam.location = c + Vector((math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el))) * r * 2.6
cam.rotation_euler = (c - cam.location).to_track_quat('-Z', 'Y').to_euler()
for name, e, loc in (('key', 30, (0.9, -1.1, 1.4)), ('fill', 10, (-1.2, -0.6, 0.5)), ('rim', 25, (-0.6, 1.3, 1.0))):
    L = bpy.data.lights.new(name, 'AREA'); L.energy = e; L.size = 1.0
    o = bpy.data.objects.new(name, L); sc.collection.objects.link(o)
    o.location = c + Vector(loc); o.rotation_euler = (c - o.location).to_track_quat('-Z', 'Y').to_euler()
w = sc.world or bpy.data.worlds.new('w'); sc.world = w; w.use_nodes = True
w.node_tree.nodes['Background'].inputs['Color'].default_value = (0.55, 0.56, 0.6, 1)
w.node_tree.nodes['Background'].inputs['Strength'].default_value = 0.35
r_ = sc.render
r_.engine = 'BLENDER_EEVEE' if 'BLENDER_EEVEE' in {e.identifier for e in bpy.types.RenderSettings.bl_rna.properties['engine'].enum_items} else 'BLENDER_EEVEE_NEXT'
r_.resolution_x, r_.resolution_y = 1400, 1000
vts = {e.identifier for e in sc.view_settings.bl_rna.properties['view_transform'].enum_items}
sc.view_settings.view_transform = 'Khronos PBR Neutral' if 'Khronos PBR Neutral' in vts else 'Standard'
r_.filepath = OUT
bpy.ops.render.render(write_still=True)
