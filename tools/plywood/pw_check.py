"""Проверка фанерной версии в 3D: детали, серво, подшипники, головки осей, электроника.
1) в нулевой позе — ничто ни во что не входит (шипы в пазах, серво в окнах);
2) по сетке поз передней левой лапы (плечо, бедро, колено) — звенья не задевают друг друга и корпус.
python pw_check.py  ->  отчёт в консоль и check.json
"""
import json, itertools, numpy as np, manifold3d as mf
import pw_geom as G

V_TOL = 1.0      # мм³ — меньше считаем касанием


def man_poly(poly, thick, M):
    out = []
    for g in getattr(poly, 'geoms', [poly]):
        rings = [np.array(g.exterior.coords)[:-1]] + [np.array(r.coords)[:-1] for r in g.interiors]
        cs = mf.CrossSection([r.astype(float) for r in rings], mf.FillRule.EvenOdd)
        out.append(mf.Manifold.extrude(cs, thick).transform(M[:3, :4]))
    m = out[0]
    for o in out[1:]:
        m = m + o
    return m


def part_man(p, Minst=np.eye(4)):
    L = np.eye(4); L[:3, 0], L[:3, 1], L[:3, 2] = p.e1, p.e2, p.n; L[:3, 3] = p.O - p.n * p.thick / 2
    return man_poly(p.poly, p.thick, Minst @ L)


def boxm(lo, hi, M=np.eye(4)):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    return mf.Manifold.cube(list(hi - lo)).translate(list(lo)).transform(M[:3, :4])


def cyl(r, z0, z1, M=np.eye(4), n=32):
    return mf.Manifold.cylinder(z1 - z0, r, r, n).translate([0, 0, z0]).transform(M[:3, :4])


def frame(o, xs, ys, zs):
    M = np.eye(4); M[:3, 0], M[:3, 1], M[:3, 2], M[:3, 3] = xs, ys, zs, o; return M


def servo(M):
    (x0, x1), (y0, y1), (z0, z1) = G.SV_CASE
    return boxm((x0, y0, z0), (x1, y1, z1), M) + boxm((G.SV_EARS_X[0], y0, G.SV_EARS_Z[0]), (G.SV_EARS_X[1], y1, G.SV_EARS_Z[1]), M)


def horn(M):
    return cyl(7, 0, G.HF - 3, M) + cyl(12.5, G.HF - 3, G.HF, M)


def solids_FL(LEG="FL"):
    """[(имя, звено, manifold)] для корпуса и одной лапы (по умолчанию передней левой) в нулевой позе."""
    ps = G.build()
    S = []
    for p, M, link, leg in G.instances(ps):
        if leg not in (None, LEG):
            continue
        S.append((p.code + ('*' if M[0, 0] < 0 else ''), link, part_man(p, M)))
    ys = G.YS
    fx, sy = G.LEGS[LEG]
    MB = G.S(fx, sy)                                      # корпус и скоба — зеркала
    ML = G.S(1, sy, dx=0 if fx > 0 else -2 * G.HIP_X)     # бедро и голень — перенос
    S0 = len(S)
    # серво
    sh = frame((G.SH_CASE_TOP, G.SH_Y, 0), (0, 0, -1), (0, 1, 0), (1, 0, 0))
    S += [('серво плеча', 'body', servo(sh)), ('качалка плеча', 'bracket', horn(sh))]
    for s in (-1,):                                        # заднее плечевое серво той же стороны — в корпусе
        S.append(('серво плеча заднее', 'body', servo(np.diag([-1, 1, 1, 1]) @ sh)))
    S.append(('серво плеча правое', 'body', servo(np.diag([1, -1, 1, 1]) @ sh)))
    hp = frame((G.HIP_X, ys['case'][1], 0), (0, 0, -1), (-1, 0, 0), (0, 1, 0))
    S += [('серво бедра', 'bracket', servo(hp)), ('качалка бедра', 'thigh', horn(hp))]
    kn = frame((G.HIP_X, ys['case'][1], G.KZ), (0, 0, 1), (1, 0, 0), (0, 1, 0))
    S += [('серво колена', 'shin', servo(kn)), ('качалка колена', 'thigh', horn(kn))]
    # оси M5: головки и гайки
    yh = ys['TI'][0] + 3 - 1                                  # головка в расточке подшипника, под ней шайба 1 мм
    S += [('головка оси бедра', 'bracket', cyl(4.25, yh - 5, yh, frame((G.HIP_X, 0, 0), (1, 0, 0), (0, 0, -1), (0, 1, 0)))),
          ('головка оси колена', 'shin', cyl(4.25, yh - 5, yh, frame((G.HIP_X, 0, G.KZ), (1, 0, 0), (0, 0, -1), (0, 1, 0))))]
    ax = frame((0, G.SH_Y, 0), (0, 1, 0), (0, 0, 1), (1, 0, 0))
    S += [('головка оси плеча', 'body', cyl(4.25, G.BOX[1], G.BOX[1] + 5, ax)),
          ('гайка оси плеча', 'body', cyl(4.6, G.P2X[0] + 3 - 1 - 5, G.P2X[0] + 3 - 1, ax))]
    legpart = {'серво бедра': MB, 'головка оси бедра': MB, 'качалка плеча': MB, 'серво плеча': MB, 'серво колена': ML,
               'качалка бедра': ML, 'качалка колена': ML, 'головка оси колена': ML, 'головка оси плеча': MB, 'гайка оси плеча': MB}
    S = S[:S0] + [(n, l, m.transform(legpart.get(n, np.eye(4))[:3, :4]) if n in legpart else m) for n, l, m in S[S0:]]
    # электроника
    S += [('аккумулятор 95x47x25', 'body', boxm((-47.5, -23.4, G.BOT_Z[1]), (47.5, 23.4, G.BOT_Z[1] + 25))),
          ('Raspberry Pi', 'body', boxm((-42.5, -28, G.DECK_Z[1] + 5), (42.5, 28, G.DECK_Z[1] + 23.6))),
          ('PCA9685', 'body', boxm((-31, -12.7, 21), (31, 12.7, G.TOP_Z[0] - 6))),
          ('LCD', 'body', boxm((-50, -40, G.TOP_Z[1]), (-14, 40, G.TOP_Z[1] + 25))),
          ('камера', 'body', boxm((G.BOX[0] - 4, -12.5, -14), (G.BOX[0], 12.5, 10))),
          ('выключатель', 'body', boxm((-9.6, G.BODY_W - 20, 19.4), (9.6, G.BODY_W - G.T, 32.6))),
          ('UBEC', 'body', boxm((-22, 27, G.BOT_Z[1]), (23, 37, G.BOT_Z[1] + 27)))]
    return S


def overlap(a, b):
    if not np.all(np.array(a.bounding_box()[:3]) < np.array(b.bounding_box()[3:])) or not np.all(np.array(b.bounding_box()[:3]) < np.array(a.bounding_box()[3:])):
        return 0.0
    return (a ^ b).volume()


def static_check(S):
    bad = []
    for (na, la, a), (nb, lb, b) in itertools.combinations(S, 2):
        v = overlap(a, b)
        if v > V_TOL:
            bad.append((na, nb, round(v, 1)))
    return bad


def pose_check(S, grid, LEG='FL'):
    by = {}
    for n, l, m in S:
        by.setdefault(l, []).append((n, m))
    res = []
    pairs = [('body', 'bracket'), ('body', 'thigh'), ('body', 'shin'), ('bracket', 'thigh'), ('bracket', 'shin'), ('thigh', 'shin')]
    for sh, hip, kn in grid:
        P = G.leg_pose(LEG, np.radians(sh), np.radians(hip), np.radians(kn))
        moved = {l: [(n, m.transform(P[l][:3, :4])) for n, m in L] for l, L in by.items()}
        hits = []
        for la, lb in pairs:
            for (na, a), (nb, b) in itertools.product(moved[la], moved[lb]):
                v = overlap(a, b)
                if v > V_TOL:
                    hits.append((na, nb, round(v, 1)))
        res.append(((sh, hip, kn), hits))
    return res


if __name__ == '__main__':
    S = solids_FL()
    print('тел:', len(S))
    st = static_check(S)
    print('НУЛЕВАЯ ПОЗА, пересечения:', len(st))
    for x in st:
        print('  ', x)
    grid = list(itertools.product((-31, -20, -10, 0, 15, 31), (-45, -20, 0, 20, 43, 63, 80, 90), (0, -30, -60, -86, -110, -125, -140)))
    pr = pose_check(S, grid)
    nbad = [r for r in pr if r[1]]
    print('ПОЗЫ:', len(grid), 'с пересечениями:', len(nbad))
    for (pose, hits) in nbad:
        print('  плечо %4d бедро %4d колено %5d:' % pose, '; '.join(f'{a} / {b} {v}' for a, b, v in hits[:4]))
    json.dump({'static': st, 'poses': [[list(p), h] for p, h in pr]}, open('check.json', 'w'), ensure_ascii=False, indent=0)
