"""Раскладка печатной версии по столам Bambu Lab (A1 / P1S / P1P / X1C: 256×256).

Для каждой детали: устойчивые положения (trimesh stable poses) -> то, где меньше всего поддержек (объём под нависаниями > 45°),
при достаточной площади на столе. Зеркальные копии — как в print/README.md. Детали делятся на 2 группы по настройкам:
  ostalnye — всё несущее (3 стенки, 20 % gyroid);  zheltye — крышки (2 стенки, 10 % gyroid), печатаются жёлтым.
python make_plates.py  ->  print/bambu/plate_*.3mf + plates.json
"""
import os, json, numpy as np, trimesh
from trimesh.transformations import rotation_matrix

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '../../print'))
OUT = os.path.join(ROOT, 'bambu')
BED, MARGIN, GAP = 256.0, 8.0, 6.0
EXC = (18.0 + 6, 28.0 + 6)              # запретная зона P1S/P1P/X1 в левом переднем углу (18×28) + запас
NOZ = 0.42

# (файл, обычных, зеркальных, группа)
PARTS = [
    ('kdy/L_arm_cls_cable', 2, 0, 'ostalnye'), ('kdy/R_arm_cls_cable', 2, 0, 'ostalnye'),
    ('kdy/L_wrist_cls', 2, 0, 'ostalnye'), ('kdy/R_wrist_cls', 2, 0, 'ostalnye'),
    ('kdy/foot', 4, 0, 'ostalnye'),
    ('kdy/L_arm_joint_cls_for_shoulder_reinforcement', 2, 2, 'ostalnye'),
    ('kdy/L_arm_cover_for_shoulder_reinfrocement', 2, 2, 'zheltye'),
    ('kdy/shoulder_reinforcement', 2, 2, 'ostalnye'),
    ('kdy/I_shoulder_cls', 2, 0, 'ostalnye'), ('kdy/O_shoulder', 2, 0, 'ostalnye'),
    ('kdy/non-mega_L_side_plate', 1, 0, 'ostalnye'), ('kdy/R_side_plate', 1, 0, 'ostalnye'),
    ('kdy/plate_plain', 1, 0, 'ostalnye'),
    ('kdy/non-mega_T_cover_cls', 1, 0, 'zheltye'), ('kdy/non-mega_B_cover_cls', 1, 0, 'zheltye'),
    ('kdy/F_cover', 1, 0, 'zheltye'), ('R_cover_alatoo', 1, 0, 'zheltye'), ('cam_mount', 1, 0, 'ostalnye'),
    ('kdy/raspberry_pi_platform', 1, 0, 'ostalnye'), ('kdy/servo_board_platform', 1, 0, 'ostalnye'),
]
SETTINGS = {'ostalnye': dict(walls=3, infill=20, top=4, bottom=3), 'zheltye': dict(walls=2, infill=10, top=4, bottom=3)}


def support_volume(m):
    """Объём под нависаниями круче 45° (то, что займут поддержки), мм³; и площадь опоры на столе, мм²."""
    z0 = m.bounds[0][2]
    n, a, c = m.face_normals, m.area_faces, m.triangles_center[:, 2]
    down = (n[:, 2] < -0.707) & (c > z0 + 0.3)
    sup = float((a[down] * -n[down, 2] * (c[down] - z0)).sum())
    base = float(a[(n[:, 2] < -0.95) & (c < z0 + 0.3)].sum())      # что лежит на столе (с допуском)
    return sup, base


def best_pose(m):
    cands = []
    T, prob = trimesh.poses.compute_stable_poses(m, n_samples=1, threshold=0.0)
    axis = [np.eye(4)] + [rotation_matrix(a, ax) for ax, a in (((1, 0, 0), np.pi / 2), ((1, 0, 0), -np.pi / 2),
                                                                  ((1, 0, 0), np.pi), ((0, 1, 0), np.pi / 2), ((0, 1, 0), -np.pi / 2))]
    for t in list(T[:12]) + axis:
        mm = m.copy(); mm.apply_transform(t)
        sup, base = support_volume(mm)
        h = mm.extents[2]
        fp = mm.extents[0] * mm.extents[1]
        stable = base >= max(150.0, 0.04 * fp) and h <= 3.0 * np.sqrt(max(base, 1.0)) + 40
        if max(mm.extents[:2]) > BED - 2 * MARGIN and min(mm.extents[:2]) > BED - 2 * MARGIN:
            continue
        cost = sup + 0.5 * h * 100 + (0 if stable else 1e9)          # поддержки + немного за высоту (время)
        cands.append((cost, sup, base, h, t))
    cost, sup, base, h, t = min(cands, key=lambda x: x[0])
    mm = m.copy(); mm.apply_transform(t)
    # поворот вокруг Z на минимальный прямоугольник
    pts = mm.vertices[:, :2]
    best = None
    for ang in np.radians(np.arange(0, 180, 5)):
        R = np.array([[np.cos(ang), -np.sin(ang)], [np.sin(ang), np.cos(ang)]])
        p = pts @ R.T; e = p.max(0) - p.min(0)
        if best is None or e[0] * e[1] < best[0]:
            best = (e[0] * e[1], ang)
    mm.apply_transform(rotation_matrix(best[1], (0, 0, 1)))
    mm.apply_translation(-mm.bounds[0])
    return mm, sup, base


def filament_g(m, s):
    """Грубая оценка: оболочка (стенки, верх/низ) сплошная + заполнение внутри, PLA 1.24 г/см³."""
    V = m.volume
    shell = min(V, m.area * (s['walls'] * NOZ) * 0.5 + m.area * 0.5 * ((s['top'] + s['bottom']) / 2 * 0.2))
    return (shell + (V - shell) * s['infill'] / 100) * 1.24e-3


def xs(y):
    """Начало полки по X: у нижних полок — правее запретной зоны."""
    return max(0.0, EXC[0] - MARGIN) if MARGIN + y < EXC[1] else 0.0


def pack(items):
    best = None
    keys = (lambda it: (-it[1].extents[1], -it[1].extents[0]), lambda it: (-it[1].extents[0], -it[1].extents[1]),
            lambda it: -(it[1].extents[0] * it[1].extents[1]), lambda it: -max(it[1].extents[:2]))
    for k in keys:
        for rot in (False, True):
            r = _pack([(n, m.copy()) for n, m in items], k, rot)
            if best is None or len(r) < len(best):
                best = r
    return best


def _pack(items, key, rot):
    """Полки: высокие (по Y) первыми. items: [(name, mesh)] -> [[(name, mesh, x, y)], ...]"""
    W = BED - 2 * MARGIN
    items = sorted(items, key=key)
    plates = []
    for name, m in items:
        ex, ey = m.extents[0], m.extents[1]
        if rot and ex < ey and ey > ex:
            m.apply_transform(rotation_matrix(np.pi / 2, (0, 0, 1))); m.apply_translation(-m.bounds[0]); ex, ey = m.extents[0], m.extents[1]
        if ex > W and ey <= W:
            m.apply_transform(rotation_matrix(np.pi / 2, (0, 0, 1))); m.apply_translation(-m.bounds[0]); ex, ey = ey, ex
        placed = False
        for pl in plates:
            for sh in pl['shelves']:
                if sh['x'] + ex <= W and ey <= sh['h']:
                    pl['items'].append((name, m, sh['x'], sh['y'])); sh['x'] += ex + GAP; placed = True; break
            if placed:
                break
            x0 = xs(pl['y'])
            if pl['y'] + ey <= W and x0 + ex <= W:
                pl['shelves'].append({'y': pl['y'], 'h': ey, 'x': x0 + ex + GAP})
                pl['items'].append((name, m, x0, pl['y'])); pl['y'] += ey + GAP; placed = True; break
        if not placed:
            x0 = xs(0.0)
            plates.append({'shelves': [{'y': 0.0, 'h': ey, 'x': x0 + ex + GAP}], 'items': [(name, m, x0, 0.0)], 'y': ey + GAP})
    return [p['items'] for p in plates]


if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True)
    for f in os.listdir(OUT):
        if f.endswith('.3mf'):
            os.remove(os.path.join(OUT, f))
    groups = {'ostalnye': [], 'zheltye': []}
    info = {'parts': {}}
    for f, n, nm, g in PARTS:
        src = trimesh.load(os.path.join(ROOT, f + '.stl'))
        base_name = os.path.basename(f)
        for mirror in (False, True):
            cnt = nm if mirror else n
            if not cnt:
                continue
            m = src.copy()
            if mirror:
                m.apply_transform(np.diag([-1.0, 1, 1, 1]))      # trimesh сам разворачивает грани при det < 0
            mo, sup, base = best_pose(m)
            name = base_name + ('_ZERKALO' if mirror else '')
            info['parts'][name] = {'шт': cnt, 'группа': g, 'поддержки, см³': round(sup / 1000, 1),
                                   'было поддержек, см³': round(support_volume(m)[0] / 1000, 1),
                                   'габарит': [round(float(x)) for x in mo.extents], 'г/шт': round(filament_g(mo, SETTINGS[g]))}
            for i in range(cnt):
                groups[g].append((f'{name}_{i + 1}', mo.copy()))
    k = 0
    info['plates'] = []
    for g in ('ostalnye', 'zheltye'):
        for items in pack(groups[g]):
            k += 1
            sc = trimesh.Scene()
            grams = 0.0
            for name, m, x, y in items:
                mm = m.copy(); mm.apply_translation([MARGIN + x, MARGIN + y, 0])
                sc.add_geometry(mm, geom_name=name)
                grams += filament_g(m, SETTINGS[g])
            fn = f'plate_{k}_{g}.3mf'
            sc.export(os.path.join(OUT, fn))
            info['plates'].append({'файл': fn, 'группа': g, 'деталей': len(items), 'г': round(grams),
                                   'детали': sorted(n.rsplit('_', 1)[0] for n, *_ in items)})
    info['всего, г'] = round(sum(p['г'] for p in info['plates']))
    info['всего деталей'] = sum(p['деталей'] for p in info['plates'])
    with open(os.path.join(OUT, 'plates.json'), 'w') as fh:
        json.dump(info, fh, ensure_ascii=False, indent=1)
    for p in info['plates']:
        print(p['файл'], p['деталей'], 'шт', p['г'], 'г')
    print('всего', info['всего деталей'], 'деталей', info['всего, г'], 'г')
    for n, d in info['parts'].items():
        print(f"{n:55s} x{d['шт']} {d['группа']:8s} поддержки {d['было поддержек, см³']:6} -> {d['поддержки, см³']:5} см³  {d['габарит']}  {d['г/шт']} г")
