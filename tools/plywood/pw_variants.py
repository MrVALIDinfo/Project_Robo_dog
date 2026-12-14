"""Два варианта «печать + фанера» на той же геометрии, что и фанерная версия (лапы, сервы, оси — без изменений).

A — фанера целиком (скелет) + печатная жёлтая обшивка: два капота (перед с окном камеры, зад).
    Капот держится на болтах крышки (M3x16 -> M3x30) и на осях плеч (M5x25 -> M5x30). Новых отверстий в фанере нет.
B — печатный корпус (2 половины + крышка из 2 половин) + фанерные лапы (скобы, бёдра, голени).
    Корпус = те же детали К1…К9 одним телом: все посадки (окна серво, оси плеч, гайки, стойки) — те же.
    Половины стягиваются 4 болтами M3x20 через проушины у шва x = 0. Капоты из A подходят и сюда.

python pw_variants.py [--nocheck]  ->  ../../plywood/A_obshivka/, ../../plywood/B_pechatnyi_korpus/
"""
import os, sys, json, itertools, numpy as np, manifold3d as mf, trimesh
from shapely.geometry import box, Polygon
from shapely.ops import unary_union

NOCHECK = '--nocheck' in sys.argv
sys.argv = sys.argv[:1]                 # pw_out читает размер стола из argv
import pw_geom as G
import pw_check as C
import pw_out as O

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '../../plywood'))
DIR_A = os.path.join(ROOT, 'A_obshivka')
DIR_B = os.path.join(ROOT, 'B_pechatnyi_korpus')
PLA = 1.24e-3                           # г/мм³
FILL = 0.75                             # 3 периметра + 30 % заполнения на стенках 3–8 мм ≈ 75 % от сплошного

# ---------------------------------------------------------------------------------------------------------- общее
def ext(poly, z0, z1):
    """shapely-полигон (x, y) -> manifold, выдавленный по z."""
    return C.man_poly(poly, z1 - z0, np.array([[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, z0], [0, 0, 0, 1.]]))


def ext_yz(poly, x0, x1):
    """полигон в (y, z) -> manifold толщиной x0..x1."""
    M = np.eye(4); M[:3, 0], M[:3, 1], M[:3, 2], M[:3, 3] = (0, 1, 0), (0, 0, 1), (1, 0, 0), (x0, 0, 0)
    return C.man_poly(poly, x1 - x0, M)


def cyl_z(r, c, z0, z1, n=40):
    return mf.Manifold.cylinder(z1 - z0, r, r, n).translate([c[0], c[1], z0])


def cyl_x(r, c, x0, x1, n=40):       # ось вдоль X через (y, z) = c
    return C.cyl(r, x0, x1, C.frame((0, c[0], c[1]), (0, 1, 0), (0, 0, 1), (1, 0, 0)), n)


def mirror_x(m):
    return m.mirror([1, 0, 0])


def rounded(poly, r):
    return poly.buffer(-r, join_style=1).buffer(r, join_style=1)


def to_trimesh(m):
    mesh = m.to_mesh()
    return trimesh.Trimesh(np.array(mesh.vert_properties)[:, :3], np.array(mesh.tri_verts), process=False)   # process=True сливает близкие вершины и рвёт сетку


def save_stl(m, path, flip=False):
    """STL в положении для печати: на столе (z = 0), по центру. flip — перевернуть (верх на стол)."""
    t = to_trimesh(m)
    if flip:
        t.apply_transform(trimesh.transformations.rotation_matrix(np.pi, (1, 0, 0)))
    b = t.bounds
    t.apply_translation([-(b[0][0] + b[1][0]) / 2, -(b[0][1] + b[1][1]) / 2, -b[0][2]])
    t.export(path)
    e = t.extents
    return [round(float(x), 1) for x in e]


def grams(m):
    return round(m.volume() * PLA * FILL)


# ------------------------------------------------------------------------------------------------- A: капот (обшивка)
TOP_Z0, TOP_Z1 = 58.0, 61.0           # верхняя панель капота (выше скоб плеча при любом угле: макс. 54.6)
REAR_X = (55.0, 58.5)                 # задняя стенка капота стоит на широкой части крышки
SKIRT = (G.BOX[1], G.BOX[1] + 4.0)    # передняя юбка — на торец К2, зажата осями плеч
HALF_W = 52.0
LID_BOLTS = [(G.BIX[0] + G.T, 18.0), (G.BIX[0] + G.T, -18.0), (G.BOX[0] + G.T, 0.0)]


def hood(front=True):
    """Капот передний (по +X). Задний — зеркало без окна камеры."""
    top = rounded(box(REAR_X[0], -HALF_W, SKIRT[1], HALF_W), 8.0)
    m = ext(top, TOP_Z0, TOP_Z1)
    m += ext(box(REAR_X[0], -HALF_W, REAR_X[1], HALF_W), G.TOP_Z[1], TOP_Z0 + 0.5)          # задняя стенка
    m += ext(box(REAR_X[1] - 0.5, -3.0, SKIRT[0] + 0.5, 3.0), G.TOP_Z[1], TOP_Z0 + 0.5)    # продольное ребро на хребте крышки
    for x, y in LID_BOLTS:
        m += cyl_z(4.6, (x, y), G.TOP_Z[1], TOP_Z0 + 0.5)                                    # бобышки болтов крышки
    lz, lw = G.LOW_Z, G.LOW_W
    sk = unary_union([box(-HALF_W, lz, HALF_W, TOP_Z1), box(-(lw - G.T), G.BOT_Z[0], lw - G.T, lz + 1)])
    sk = rounded(sk, 5.0)
    for s in (1, -1):
        sk = sk.difference(G.disc(G.HOLE_M5 / 2, (s * G.SH_Y, 0)))                             # оси плеч M5
    if front:
        sk = sk.difference(G.rbox(-8, -8, 8, 8, 2))                                          # окно камеры
    m += ext_yz(sk, SKIRT[0], SKIRT[1])
    for x, y in LID_BOLTS:                                                                   # M3: сквозь, головка в зенковке
        m -= cyl_z(1.7, (x, y), G.TOP_Z[1] - 1, TOP_Z1 + 1)
        m -= cyl_z(3.3, (x, y), TOP_Z0, TOP_Z1 + 1)
    return m if front else mirror_x(m)


def axle_A():
    """Оси плеча в варианте A: юбка 4 мм под головкой -> M5x30, головка на 4 мм дальше, конец на 1 мм глубже."""
    ax = C.frame((0, G.SH_Y, 0), (0, 1, 0), (0, 0, 1), (1, 0, 0))
    head = C.cyl(4.25, SKIRT[1], SKIRT[1] + 5, ax)
    tail = C.cyl(2.5, SKIRT[1] - 30, G.P2X[0] + 3 - 1 - 5, ax)          # хвост за гайкой
    return [('головка оси плеча M5x30', 'body', head), ('хвост оси плеча M5x30', 'body', tail)]


# --------------------------------------------------------------------------------------- B: печатный корпус
LUG_T = 8.0                                   # толщина проушины вдоль X (с каждой стороны шва)
LUG_BOLTS = []                                # (y, z) болтов M3 вдоль X


def body_parts_noslots():
    """Детали корпуса без пазов и косточек: шипы просто сливаются с соседями в одно тело."""
    cs, db = G.cut_slots, G.dogbone
    G.cut_slots, G.dogbone = (lambda parts: None), (lambda poly, r=None: poly)
    try:
        ps = G.build()
    finally:
        G.cut_slots, G.dogbone = cs, db
    return [(p, M) for p, M, link, leg in G.instances(ps) if link == 'body']


def fat_man(p, M, d=0.01):
    """Как C.part_man, но на d мм толще и шире: детали перекрываются, а не касаются по рёбрам
    (иначе после слияния вершин в STL получаются рёбра с 4 гранями)."""
    L = np.eye(4); L[:3, 0], L[:3, 1], L[:3, 2] = p.e1, p.e2, p.n; L[:3, 3] = p.O - p.n * (p.thick / 2 + d)
    return C.man_poly(p.poly.buffer(d, join_style=2), p.thick + 2 * d, M @ L)


def printed_body(fat=True):
    """fat=True — для STL (детали внахлёст на 0.01–0.06 мм, сетка герметична); fat=False — точная геометрия для проверки."""
    parts = body_parts_noslots()
    lid = [C.part_man(p, M) for p, M in parts if p.code == 'К7']
    rest = [fat_man(p, M, 0.01 + 0.003 * i) if fat else C.part_man(p, M) for i, (p, M) in enumerate(pm for pm in parts if pm[0].code != 'К7')]   # разные d: нет совпадающих граней
    body = mf.Manifold.batch_boolean(rest, mf.OpType.Add)
    lid = lid[0]
    bw = G.BODY_W
    lugs, holes = [], []
    for s in (1, -1):
        # верхняя: под крышкой у борта, над выключателем (он до z 32.6)
        lugs.append(ext(box(-LUG_T, s * (bw - G.T) - s * 8, LUG_T, s * (bw - G.T)), 33.5, G.TOP_Z[0] - 0.5))
        holes.append((s * (bw - G.T - 4), 36.75))
        # нижняя: снаружи нижнего борта, под краем полки. Ниже z −32 не опускать: туда заходит бедро
        # (плечо −20°, бедро 63°: угол Б1 доходит до y 48.8 при z ≤ −37.6)
        lugs.append(ext(box(-LUG_T, s * (G.LOW_W - 0.5), LUG_T, s * (bw - 2)), -32.0, G.DECK_Z[0] + 0.5))
        holes.append((s * (G.LOW_W + 4.5), -23.5))
    body = body + mf.Manifold.batch_boolean(lugs, mf.OpType.Add)
    for y, z in holes:
        body -= cyl_x(1.7, (y, z), -LUG_T - 1, LUG_T + 1)
    LUG_BOLTS[:] = holes
    big = 500
    hs_f = mf.Manifold.cube([big, big, big]).translate([0, -big / 2, -big / 2])
    hs_r = mf.Manifold.cube([big, big, big]).translate([-big, -big / 2, -big / 2])
    return body, lid, (body ^ hs_f, body ^ hs_r, lid ^ hs_f, lid ^ hs_r)


# --------------------------------------------------------------------------------------------------- проверка 3D
GRID = list(itertools.product((-31, -20, -10, 0, 15, 31), (-45, -20, 0, 20, 43, 63, 80, 90), (0, -30, -60, -86, -110, -125, -140)))


# ---- настоящие позы из 3D-модели (3d-viewer/app.js): стойка, сидя, рысь — вперёд/поворот, обычно/быстро, стоя/в приседе
L1, L2, X0, Z0, ZS, HIPY, TURN_STEP = 0.1075, 0.130, 0.0153, -0.1738, -0.118, 0.055, 0.24
SHO = {'FL': (0.093, 0.039), 'RL': (-0.093, 0.039), 'FR': (0.093, -0.039), 'RR': (-0.093, -0.039)}


def _ik(fx, fz):
    d = min(np.hypot(fx, fz), L1 + L2 - 1e-4)
    phi = np.arctan2(-fx, -fz)
    beta = np.arccos((L1 * L1 + d * d - L2 * L2) / (2 * L1 * d))
    gamma = np.arccos((L1 * L1 + L2 * L2 - d * d) / (2 * L1 * L2))
    return phi + beta, -(np.pi - gamma)


def _gait(ph0, fwd, turn, fast, cr, leg):
    S_, H = (0.085 if fast else 0.065), 0.035
    z_now = Z0 + cr * (ZS - Z0)
    shx, shy = SHO[leg]
    ph = (ph0 + (0 if leg in ('FL', 'RR') else 0.5)) % 1
    if ph < 0.5:
        k, lift = 0.5 - ph / 0.5, 0.0
    else:
        p = (ph - 0.5) / 0.5; k = -0.5 + p; lift = H * np.sin(np.pi * p)
    bx, by = shx + X0, shy + HIPY                               # только левые лапы (sy = 1)
    ang = k * TURN_STEP * turn; c, s = np.cos(ang), np.sin(ang)
    fx = bx * c - by * s - shx + k * S_ * fwd
    fy = bx * s + by * c - shy
    fz = z_now + lift
    d = np.sqrt(max(1e-6, fy * fy + fz * fz - HIPY * HIPY))
    p0 = np.arctan2(fz, fy) + np.arctan2(d, HIPY)
    a1, a2 = _ik(fx, -d)
    return np.degrees([p0, a1, a2])


def motion_poses(leg):
    P = [(0.0, 43.0, -86.0)]                                                     # стойка
    P.append((0.0, 63.0, -120.0) if leg[0] == 'R' else (0.0, 11.5, -23.0))      # сидя
    for cr in (0, 1):
        for fast in (0, 1):
            for k in range(8):
                for turn in (0, 1):
                    P.append(tuple(_gait(k / 8, 0 if turn else 1, turn, fast, cr, leg)))
    return [tuple(round(float(v), 1) for v in p) for p in P]


def check_variant(make_S, label):
    """make_S(leg) -> список тел. Статика + сетка поз (крайние углы) + настоящие позы, передняя и задняя левая лапа."""
    out = {'label': label}
    S = make_S('FL')
    out['static'] = C.static_check(S)
    out['poses'], out['motion'] = {}, {}
    for leg in ('FL', 'RL'):
        S = make_S(leg)
        pr = C.pose_check(S, GRID, leg)
        out['poses'][leg] = [(list(p), h) for p, h in pr if h]
        mp = motion_poses(leg)
        pr = C.pose_check(S, mp, leg)
        out['motion'][leg] = {'поз': len(mp), 'с касанием': [(list(p), h) for p, h in pr if h],
                              'диапазон': [[min(p[i] for p in mp), max(p[i] for p in mp)] for i in range(3)]}
    return out


def summarize(res):
    """Разделить столкновения: в рабочем диапазоне (плечо −20…31, бедро ≤ 80) и на крайних углах."""
    def working(p):
        return -20 <= p[0] <= 31 and p[1] <= 80
    s = {'static': res['static']}
    for leg, L in res['poses'].items():
        m = res['motion'][leg]
        s[leg] = {'ходьба/стойка/сидя: поз': m['поз'], 'ходьба/стойка/сидя: с касанием': m['с касанием'],
                  'диапазон углов в движении': m['диапазон'],
                  'сетка: всего поз': len(GRID), 'сетка: с касанием': len(L),
                  'в рабочем диапазоне': [x for x in L if working(x[0])],
                  'пары на крайних углах': sorted({(a, b) for p, h in L if not working(p) for a, b, v in h})}
    return s


def base_S(leg):
    S = C.solids_FL(leg)
    return S


def S_A(leg):
    S = [x for x in base_S(leg) if x[0] != 'головка оси плеча']
    return S + axle_A() + [('капот передний', 'body', HOOD_F), ('капот задний', 'body', HOOD_R)]


def S_B(leg):
    S = [x for x in base_S(leg) if not (x[1] == 'body' and x[0].startswith('К'))]
    return S + [('печатный корпус', 'body', BODY), ('печатная крышка', 'body', LID)]


def S_B_hoods(leg):
    S = [x for x in S_B(leg) if x[0] != 'головка оси плеча']
    return S + axle_A() + [('капот передний', 'body', HOOD_F), ('капот задний', 'body', HOOD_R)]


# ---------------------------------------------------------------------------------------------------- DXF для B
def dxf_legs(outdir):
    os.makedirs(os.path.join(outdir, 'dxf', 'detali'), exist_ok=True)
    for f in os.listdir(os.path.join(outdir, 'dxf')):
        if f.endswith('.dxf'):
            os.remove(os.path.join(outdir, 'dxf', f))
    for f in os.listdir(os.path.join(outdir, 'dxf', 'detali')):
        os.remove(os.path.join(outdir, 'dxf', 'detali', f))
    O.write_dxf(os.path.join(outdir, 'dxf', '0_TEST.dxf'), [('TEST', O.flat(O.test_part()))])
    items, n, area = [], 0, 0.0
    for p, q in O.unique_parts():
        if p.link == 'body':
            continue
        g = O.flat(p)
        O.write_dxf(os.path.join(outdir, 'dxf', 'detali', f'{O.lat(p.code.split(".")[0])}_x{q}.dxf'), [(O.lat(p.code), g)])
        items += [(O.lat(p.code.split('.')[0]), g)] * q
        n += q
        area += p.poly.area * q
    sheets = O.pack(items, O.BED[0], O.BED[1], O.GAP)
    for i, sh in enumerate(sheets):
        O.write_dxf(os.path.join(outdir, 'dxf', f'list_{i + 1}_{int(O.BED[0])}x{int(O.BED[1])}.dxf'), sh, O.BED[0], O.BED[1])
    return n, len(sheets), area


def plywood_mass(link_filter):
    a = sum(p.poly.area * p.qty for p in O.PARTS if p.qty and link_filter(p.link))
    return a, round(a * G.T * 0.65e-3)


# ---------------------------------------------------------------------------------------------------------- main
HOOD_F = hood(True)
HOOD_R = hood(False)
_, _, HALVES = printed_body(True)          # в STL
BODY, LID, _ = printed_body(False)         # в проверку и превью

if __name__ == '__main__':
    os.makedirs(os.path.join(DIR_A, 'stl'), exist_ok=True)
    os.makedirs(os.path.join(DIR_B, 'stl'), exist_ok=True)
    info = {'hood': {}, 'body': {}}
    for name, m, flip in (('kapot_perednij', HOOD_F, True), ('kapot_zadnij', HOOD_R, True)):
        for d in (DIR_A, DIR_B):
            ext_ = save_stl(m, os.path.join(d, 'stl', f'{name}.stl'), flip)
        info['hood'][name] = {'габарит, мм': ext_, 'г': grams(m)}
    bf, br, lf, lr = HALVES
    for name, m, flip in (('korpus_perednyaya_polovina', bf, False), ('korpus_zadnyaya_polovina', br, False),
                          ('kryshka_perednyaya_polovina', lf, False), ('kryshka_zadnyaya_polovina', lr, False)):
        info['body'][name] = {'габарит, мм': save_stl(m, os.path.join(DIR_B, 'stl', f'{name}.stl'), flip), 'г': grams(m)}
    nB, sheetsB, areaB = dxf_legs(DIR_B)
    a_all, m_all = plywood_mass(lambda l: True)
    a_body, m_body = plywood_mass(lambda l: l == 'body')
    info['plywood'] = {'A: деталей': sum(q for p, q in O.unique_parts()), 'A: фанера, г': m_all,
                       'B: деталей (лапы)': nB, 'B: листов 600x400': sheetsB, 'B: фанера лап, г': m_all - m_body,
                       'корпус из фанеры, г': m_body, 'B: болты стяжки (y, z)': [(round(y, 1), round(z, 1)) for y, z in LUG_BOLTS]}
    print(json.dumps(info, ensure_ascii=False, indent=1))
    if not NOCHECK:
        rep = {}
        for label, fn in (('A', S_A), ('B', S_B), ('B+капоты', S_B_hoods)):
            r = check_variant(fn, label)
            rep[label] = summarize(r)
            print(label, json.dumps(rep[label], ensure_ascii=False, default=str), flush=True)
        info['check'] = rep
    with open(os.path.join(os.path.dirname(__file__), 'variants.json'), 'w') as f:
        json.dump(info, f, ensure_ascii=False, indent=1, default=str)
