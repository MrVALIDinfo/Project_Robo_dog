"""Превью вариантов A и B: GLB из геометрии (стойка) -> Blender (кадр спереди-сбоку).
python pw_variants_render.py  ->  ../../plywood/A_obshivka/preview.png, ../../plywood/B_pechatnyi_korpus/preview.png
"""
import os, subprocess, sys, tempfile, numpy as np, trimesh
import pw_variants as V
import pw_out as O
import pw_check as C

YEL, WOOD, DARK = '#f2c200', '#d9b27a', '#2a2d33'
BL = os.path.join(os.path.dirname(__file__), 'blender_still.py')


def tm(m, col):
    t = V.to_trimesh(m)
    t.visual.face_colors = trimesh.visual.color.hex_to_rgba(col)
    return t


def part_mesh(p, M, col):
    return tm(C.part_man(p, M), col)


def glb(variant, path):
    st = O.stand()
    pose = {leg: V.G.leg_pose(leg, st['sh'], st['hip'], st['knee']) for leg in V.G.LEGS}
    sc = trimesh.Scene()
    for p, M, col in O.scene(**st, servos=True, electronics=False):
        if p.code == '·':                                        # серво и качалки
            sc.add_geometry(part_mesh(p, M, DARK if col == '#2a2d33' else '#c9ccd2'))
            continue
        if variant == 'B' and p.link == 'body':
            continue
        sc.add_geometry(part_mesh(p, M, WOOD))
    if variant == 'B':
        sc.add_geometry(tm(V.BODY, YEL)); sc.add_geometry(tm(V.LID, YEL))
    sc.add_geometry(tm(V.HOOD_F, YEL)); sc.add_geometry(tm(V.HOOD_R, YEL))
    sc.apply_transform(trimesh.transformations.rotation_matrix(-np.pi / 2, (1, 0, 0)) @ trimesh.transformations.scale_matrix(0.001))   # glTF: Y вверх
    sc.export(path)


if __name__ == '__main__':
    for variant, d in (('A', V.DIR_A), ('B', V.DIR_B)):
        g = os.path.join(tempfile.gettempdir(), f'pw_{variant}.glb')
        glb(variant, g)
        subprocess.run(['blender', '-b', '--factory-startup', '-P', BL, '--', g, os.path.join(d, 'preview.png')], check=True,
                       stdout=subprocess.DEVNULL)
        print(variant, 'ok')
