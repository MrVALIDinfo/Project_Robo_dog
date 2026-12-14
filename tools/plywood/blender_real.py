"""blender -b --factory-startup -P blender_real.py -- scene.glb outdir   ->  outdir/render_1..3.png (Cycles)"""
import bpy, math, os, sys
from mathutils import Vector

GLB, OUT = sys.argv[sys.argv.index('--') + 1:][:2]
sc = bpy.context.scene
for o in list(bpy.data.objects):
    bpy.data.objects.remove(o, do_unlink=True)
bpy.ops.import_scene.gltf(filepath=GLB)
meshes = [o for o in sc.objects if o.type == 'MESH']


def new_mat(name):
    m = bpy.data.materials.new(name); m.use_nodes = True
    nt = m.node_tree; b = nt.nodes['Principled BSDF']
    return m, nt, b


def vcol(nt):
    n = nt.nodes.new('ShaderNodeVertexColor'); n.layer_name = 'Col' if False else ''
    return n


# фанера: цвет из атрибута (светлая грань / подгоревший торец) × волокна
wood, nt, b = new_mat('plywood')
attr = nt.nodes.new('ShaderNodeAttribute'); attr.attribute_name = 'Col'; attr.attribute_type = 'GEOMETRY'
tc = nt.nodes.new('ShaderNodeTexCoord')
mp = nt.nodes.new('ShaderNodeMapping'); mp.inputs['Scale'].default_value = (6, 60, 6)
nz = nt.nodes.new('ShaderNodeTexNoise'); nz.inputs['Scale'].default_value = 18; nz.inputs['Detail'].default_value = 6
nz.inputs['Distortion'].default_value = 1.5
ramp = nt.nodes.new('ShaderNodeValToRGB')
ramp.color_ramp.elements[0].position = 0.35; ramp.color_ramp.elements[0].color = (0.80, 0.80, 0.80, 1)
ramp.color_ramp.elements[1].position = 0.70; ramp.color_ramp.elements[1].color = (1.05, 1.05, 1.05, 1)
mul = nt.nodes.new('ShaderNodeMixRGB'); mul.blend_type = 'MULTIPLY'; mul.inputs['Fac'].default_value = 1
gam = nt.nodes.new('ShaderNodeGamma'); gam.inputs['Gamma'].default_value = 2.2
nt.links.new(tc.outputs['Object'], mp.inputs['Vector']); nt.links.new(mp.outputs['Vector'], nz.inputs['Vector'])
nt.links.new(nz.outputs['Fac'], ramp.inputs['Fac'])
nt.links.new(attr.outputs['Color'], gam.inputs['Color']); nt.links.new(gam.outputs['Color'], mul.inputs['Color1']); nt.links.new(ramp.outputs['Color'], mul.inputs['Color2'])
nt.links.new(mul.outputs['Color'], b.inputs['Base Color'])
b.inputs['Roughness'].default_value = 0.72

# жёлтый PLA: полуматовый, лёгкие слои печати
pla, nt, b = new_mat('pla')
b.inputs['Base Color'].default_value = (0.88, 0.55, 0.0, 1)
b.inputs['Roughness'].default_value = 0.42
wv = nt.nodes.new('ShaderNodeTexWave'); wv.wave_type = 'BANDS'; wv.bands_direction = 'Z'
wv.inputs['Scale'].default_value = 900; tc2 = nt.nodes.new('ShaderNodeTexCoord')
nt.links.new(tc2.outputs['Object'], wv.inputs['Vector'])
bump = nt.nodes.new('ShaderNodeBump'); bump.inputs['Strength'].default_value = 0.04
nt.links.new(wv.outputs['Fac'], bump.inputs['Height']); nt.links.new(bump.outputs['Normal'], b.inputs['Normal'])

servo, nt, b = new_mat('servo'); b.inputs['Base Color'].default_value = (0.02, 0.02, 0.025, 1); b.inputs['Roughness'].default_value = 0.5
horn, nt, b = new_mat('horn'); b.inputs['Base Color'].default_value = (0.75, 0.76, 0.78, 1); b.inputs['Metallic'].default_value = 1
b.inputs['Roughness'].default_value = 0.3
elec, nt, b = new_mat('elec')
a2 = nt.nodes.new('ShaderNodeAttribute'); a2.attribute_name = 'Col'; a2.attribute_type = 'GEOMETRY'
g2 = nt.nodes.new('ShaderNodeGamma'); g2.inputs['Gamma'].default_value = 2.2
nt.links.new(a2.outputs['Color'], g2.inputs['Color']); nt.links.new(g2.outputs['Color'], b.inputs['Base Color']); b.inputs['Roughness'].default_value = 0.45

for o in meshes:
    n = o.name.split('_')[0].split('.')[0]
    mat = {'wood': wood, 'pla': pla, 'servo': servo, 'horn': horn, 'elec': elec}.get(n, servo)
    o.data.materials.clear(); o.data.materials.append(mat)
    if o.data.color_attributes:
        o.data.color_attributes[0].name = 'Col'
    for poly in o.data.polygons:
        poly.use_smooth = False

lo, hi = Vector((1e9,) * 3), Vector((-1e9,) * 3)
for o in meshes:
    for c in o.bound_box:
        w = o.matrix_world @ Vector(c); lo = Vector(map(min, lo, w)); hi = Vector(map(max, hi, w))
c, r = (lo + hi) / 2, (hi - lo).length / 2

# пол
bpy.ops.mesh.primitive_plane_add(size=6, location=(c.x, c.y, lo.z))
floor = sc.objects[-1] if sc.objects[-1].type == 'MESH' else bpy.context.active_object
fm, nt, b = new_mat('floor'); b.inputs['Base Color'].default_value = (0.62, 0.62, 0.6, 1); b.inputs['Roughness'].default_value = 0.85
floor.data.materials.append(fm)

# свет: студийный HDRI + ключевой мягкий бокс
w = sc.world or bpy.data.worlds.new('w'); sc.world = w; w.use_nodes = True
wn = w.node_tree; wn.nodes.clear()
out = wn.nodes.new('ShaderNodeOutputWorld'); bg = wn.nodes.new('ShaderNodeBackground')
env = wn.nodes.new('ShaderNodeTexEnvironment')
hdr = os.path.join(bpy.utils.system_resource('DATAFILES', path='studiolights/world'), 'studio.exr')
if os.path.exists(hdr):
    env.image = bpy.data.images.load(hdr); wn.links.new(env.outputs['Color'], bg.inputs['Color'])
bg.inputs['Strength'].default_value = 0.35
wn.links.new(bg.outputs['Background'], out.inputs['Surface'])
for name, e, loc, size in (('key', 14, (0.6, -0.8, 1.1), 0.8), ('fill', 3, (-0.9, -0.3, 0.5), 1.2), ('rim', 7, (-0.4, 0.9, 0.8), 0.8)):
    L = bpy.data.lights.new(name, 'AREA'); L.energy = e; L.size = size
    o = bpy.data.objects.new(name, L); sc.collection.objects.link(o)
    o.location = c + Vector(loc); o.rotation_euler = (c - o.location).to_track_quat('-Z', 'Y').to_euler()

r_ = sc.render
r_.engine = 'CYCLES'
QUICK = os.environ.get('QUICK') == '1'
sc.cycles.samples = 16 if QUICK else 96; sc.cycles.use_denoising = True
try:
    prefs = bpy.context.preferences.addons['cycles'].preferences
    for t in ('OPTIX', 'CUDA', 'HIP', 'ONEAPI'):
        try:
            prefs.compute_device_type = t; prefs.get_devices()
            if any(d.type == t for d in prefs.devices):
                for d in prefs.devices: d.use = True
                sc.cycles.device = 'GPU'; break
        except Exception:
            pass
except Exception:
    pass
r_.resolution_x, r_.resolution_y = 1600, 1100
r_.resolution_percentage = 40 if QUICK else 100
vts = {e.identifier for e in sc.view_settings.bl_rna.properties['view_transform'].enum_items}
sc.view_settings.view_transform = 'Khronos PBR Neutral' if 'Khronos PBR Neutral' in vts else 'Standard'

cam = bpy.data.objects.new('cam', bpy.data.cameras.new('cam')); sc.collection.objects.link(cam); sc.camera = cam
cam.data.lens = 50
VIEWS = ((-0.70, 0.30, 3.3), (-1.571, 0.10, 3.4), (2.35, 0.50, 3.3))
for i, (az, el, dist) in enumerate(VIEWS[:1] if QUICK else VIEWS, 1):
    cam.location = c + Vector((math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el))) * r * dist
    cam.rotation_euler = (c - cam.location).to_track_quat('-Z', 'Y').to_euler()
    r_.filepath = os.path.join(OUT, f'render_{i}.png')
    bpy.ops.render.render(write_still=True)
    print('RENDERED', r_.filepath, flush=True)
