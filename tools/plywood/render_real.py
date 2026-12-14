"""Реалистичный рендер варианта A (или B): фанера с подгоревшими торцами, жёлтый пластик, сервы, электроника.
python render_real.py [A|B]  ->  ../../plywood/<вариант>/render_1..3.png   (Blender Cycles)
"""
import os, sys, subprocess, tempfile, numpy as np, trimesh
VAR = (sys.argv[1] if len(sys.argv) > 1 else 'A').upper()     # до импорта pw_variants: он обрезает argv
import pw_variants as V
import pw_out as O
import pw_check as C

OUT = V.DIR_A if VAR == 'A' else V.DIR_B
BL = os.path.join(os.path.dirname(__file__), 'blender_real.py')
WOOD, BURNT = (222, 190, 140), (92, 58, 34)


def wood_mesh(p, M):
    """Пластина: лицевые грани — светлая берёза, торцы (рез лазера) — подгоревшие."""
    t = V.to_trimesh(C.part_man(p, M))
    t.unmerge_vertices()
    n = M[:3, :3] @ np.asarray(p.n, float)
    side = np.abs(t.face_normals @ n) < 0.5
    fc = np.tile(np.array(WOOD + (255,), np.uint8), (len(t.faces), 1))
    fc[side] = BURNT + (255,)
    t.visual.face_colors = fc
    return t


def plain(m, rgb):
    t = V.to_trimesh(m) if not isinstance(m, trimesh.Trimesh) else m
    t.unmerge_vertices()
    t.visual.face_colors = np.tile(np.array(tuple(rgb) + (255,), np.uint8), (len(t.faces), 1))
    return t


def hexrgb(h):
    return tuple(int(h[i:i + 2], 16) for i in (1, 3, 5))


def build_glb(path):
    st = O.stand()
    sc = trimesh.Scene()
    k = 0
    for p, M, col in O.scene(**st, servos=True, electronics=False):
        k += 1
        if p.code == '·':
            name = 'servo' if col == '#2a2d33' else 'horn'
            sc.add_geometry(plain(C.part_man(p, M), hexrgb(col)), geom_name=f'{name}_{k}')
        elif VAR == 'B' and p.link == 'body':
            continue
        else:
            sc.add_geometry(wood_mesh(p, M), geom_name=f'wood_{k}')
    for s, col in O.elec():
        k += 1
        sc.add_geometry(plain(C.part_man(s, np.eye(4)), hexrgb(col)), geom_name=f'elec_{k}')
    pla = [V.HOOD_F, V.HOOD_R] + ([V.BODY, V.LID] if VAR == 'B' else [])
    for m in pla:
        k += 1
        sc.add_geometry(plain(m, (242, 190, 0)), geom_name=f'pla_{k}')
    sc.apply_transform(trimesh.transformations.rotation_matrix(-np.pi / 2, (1, 0, 0)) @ trimesh.transformations.scale_matrix(0.001))
    sc.export(path)


if __name__ == '__main__':
    g = os.path.join(tempfile.gettempdir(), f'real_{VAR}.glb')
    build_glb(g)
    subprocess.run(['blender', '-b', '--factory-startup', '-P', BL, '--', g, OUT], check=True)
