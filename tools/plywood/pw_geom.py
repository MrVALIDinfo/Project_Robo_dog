"""Фанерная версия SpotMicro под фрезер: все детали — плоские пластины 4 мм.

Кинематика как в URDF mike4192 (программа подходит без изменений):
  оси плеч x = ±93 мм; ось отведения (вдоль X) на y = ±39, z = 0; бедро 107.5 мм; голень 130 мм; стопа на y = ±94.
Мировая система (мм): X вперёд, Y влево, Z вверх; все суставы в нуле (лапы вниз). Детали описаны для передней левой лапы
и передней половины корпуса; остальные — зеркала (плоскую деталь достаточно перевернуть).

Каждая деталь: плоский контур (shapely) в своей плоскости (u, v) -> мир: O + u*e1 + v*e2, толщина вдоль n = e1 x e2.
Сустав везде одинаковый: серво держит одна деталь (окно под корпус + ушки на болтах M4), другая охватывает его скобой:
с одной стороны — металлическая качалка 25T, с другой — подшипник F625zz на оси M5, соосной валу.
"""
import numpy as np
from shapely.geometry import Polygon, Point, box, LineString
from shapely.ops import unary_union
from shapely import affinity

T = 4.0                 # фанера
TOOL_R = 1.65           # фреза 3.175 мм (1/8") — радиус «собачьих косточек» в углах пазов
EPS = 0.02

# ---- серво PDI-HV5523MG (система серво: начало — центр вала на верхней грани, z — вдоль вала, x — от корпуса к валу)
SV_CASE = ((-30.4, 10.1), (-10.1, 10.1), (-38.0, 0.0))
SV_EARS_Z = (-11.5, -9.0)           # фланец с ушками, толщина 2.5
SV_EARS_X = (-37.4, 17.1)
SV_HOLES = [(-34.9, -5), (-34.9, 5), (14.6, -5), (14.6, 5)]
CLR = 0.3                # зазор окна под корпус серво
HF = 8.0                 # от верха корпуса до привалочной плоскости металлической качалки 25T
BEAR_D, BEAR_W = 16.0, 5.0          # F625zz
HOLE_M3, HOLE_M4, HOLE_M5 = 3.4, 4.4, 5.4
NUT_M5_AF, NUT_M3_AF = 8.1, 5.6

# ---- кинематика
HIP_X, SH_Y, KNEE_DZ, FOOT_DZ, FOOT_Y = 93.0, 39.0, -107.5, -130.0, 94.0

# ---- раскладка вдоль Y (передняя левая лапа). Стек: бедро-внутр. | шайба | задняя стенка держателя (2 слоя, в одном гайка M5)
#      | зазор | корпус серво 38 | ... ушки на внешней стенке держателя ... | качалка | бедро-наружн.
GAP_W = 1.0              # шайба между подшипником и неподвижной деталью
GAP_CB = 5.5             # от задней стенки до дна корпуса серво (конец оси M5x16 не упирается в серво)


def _ystack(ya):
    s = {}
    s['TI'] = (ya, ya + 2 * T)                       # бедро внутреннее (2 слоя, подшипники)
    s['BP'] = (ya + 2 * T + GAP_W, ya + 4 * T + GAP_W)   # задняя стенка держателя (BPb наружу, BPa с гайкой)
    cb = s['BP'][1] + GAP_CB                          # дно корпуса серво
    s['case'] = (cb, cb + 38.0)
    s['EP'] = (cb + 38.0 + SV_EARS_Z[0] - 2 * T, cb + 38.0 + SV_EARS_Z[0])   # стенка с ушками (ушки снаружи)
    s['horn'] = cb + 38.0 + HF
    s['TO'] = (s['horn'], s['horn'] + 2 * T)
    return s


_s0 = _ystack(0.0)
YA = FOOT_Y - (_s0['BP'][0] + _s0['EP'][1]) / 2      # стопа — посередине голени (между BP и EP)
YS = _ystack(YA)

# ---- раскладка вдоль X (передняя половина)
P1X = (HIP_X - 10.1 - CLR - 2 * T, HIP_X - 10.1 - CLR)        # скоба плеча: пластина на качалке (2 слоя)
P2X = (HIP_X + 10.1 + CLR, HIP_X + 10.1 + CLR + 2 * T)        # скоба плеча: пластина с подшипником
SH_CASE_TOP = P1X[0] - HF                                      # верх корпуса плечевого серво
BI_IN = SH_CASE_TOP + SV_EARS_Z[1]                             # ушки плечевого серво прижаты к внутренней грани переборки
BIX = (BI_IN, BI_IN + 2 * T)
BOX = (P2X[1] + GAP_W, P2X[1] + GAP_W + 2 * T)                 # торцевая переборка (ось плеча)
BODY_W = 55.0             # полуширина корпуса
END_W = 50.0              # полуширина торцевых переборок
BOT_Z = (-49.0, -45.0)    # дно
TOP_Z = (40.0, 44.0)      # крышка
DECK_Z = (-15.0, -11.0)   # полка электроники
SPINE_W = 12.0            # полуширина крышки над промежутком плечо–торец
LOW_W, LOW_Z = 44.0, -20.0  # ниже LOW_Z корпус уже (полуширина LOW_W)
BRK_Z = (-21.0, 41.0)     # высота скобы плеча (держатель серво бедра)
KZ = KNEE_DZ
SHIN_TOP = KZ + 21.0
FOOT_BOT = KZ + FOOT_DZ + 2.0          # фанера; +2 мм резина = 130 мм от оси колена


def unit(v):
    v = np.asarray(v, float); return v / np.linalg.norm(v)


class Part:
    """Плоская деталь. link: body | bracket | thigh | shin. qty — штук на всю собаку."""
    def __init__(self, code, title, poly, O, e1, e2, link, qty, thick=T, note='', group=None):
        self.code, self.title, self.poly = code, title, poly
        self.O, self.e1, self.e2 = np.asarray(O, float), unit(e1), unit(e2)
        self.n = np.cross(self.e1, self.e2)
        self.thick, self.link, self.qty, self.note = thick, link, qty, note
        self.group = group or link
        self.tabs_into = []
        self.dogbone = True

    def w(self, uv):
        uv = np.asarray(uv, float)
        return self.O + uv[..., :1] * self.e1 + uv[..., 1:2] * self.e2

    def uv(self, P):
        d = np.asarray(P, float) - self.O
        return np.stack([d @ self.e1, d @ self.e2], -1)


def px(code, title, poly_yz, x0, x1, link, qty, **k):      # пластина поперёк X: (u, v) = (y, z)
    return Part(code, title, poly_yz, ((x0 + x1) / 2, 0, 0), (0, 1, 0), (0, 0, 1), link, qty, thick=x1 - x0, **k)


def py(code, title, poly_xz, y0, y1, link, qty, **k):      # пластина поперёк Y: (u, v) = (x, z)
    return Part(code, title, poly_xz, (0, (y0 + y1) / 2, 0), (1, 0, 0), (0, 0, 1), link, qty, thick=y1 - y0, **k)


def pz(code, title, poly_xy, z0, z1, link, qty, **k):      # пластина поперёк Z: (u, v) = (x, y)
    return Part(code, title, poly_xy, (0, 0, (z0 + z1) / 2), (1, 0, 0), (0, 1, 0), link, qty, thick=z1 - z0, **k)


def disc(r, c=(0, 0)):
    return Point(c).buffer(r, quad_segs=16)


def hexagon(af, c=(0, 0), ang=0.0):
    R = af / np.sqrt(3)
    return Polygon([(c[0] + R * np.cos(np.radians(ang + 60 * k)), c[1] + R * np.sin(np.radians(ang + 60 * k))) for k in range(6)])


def rbox(x0, y0, x1, y1, r=3.0):
    return box(x0, y0, x1, y1).buffer(-r, join_style='mitre').buffer(r, quad_segs=6)


def tabs(edge_a, edge_b, out, centers, length, depth):
    """Прямоугольные шипы на ребре a->b, наружу по out."""
    A, B, o = np.array(edge_a, float), np.array(edge_b, float), unit(out)
    d = unit(B - A)
    res = []
    for c in centers:
        p0, p1 = A + d * (c - length / 2), A + d * (c + length / 2)
        res.append(Polygon([p0, p1, p1 + o * depth, p0 + o * depth]))
    return unary_union(res)


def tslot(edge_pt, inward, along):
    """Т-паз под болт M3x16 с гайкой: со стороны ребра (edge_pt, inward — внутрь детали, along — вдоль ребра)."""
    E, i, a = np.array(edge_pt, float), unit(inward), unit(along)
    sh = Polygon([E - a * 1.7, E + a * 1.7, E + a * 1.7 + i * 11.0, E - a * 1.7 + i * 11.0])
    n0, n1 = E + i * 4.2, E + i * 6.8
    nut = Polygon([n0 - a * 2.85, n0 + a * 2.85, n1 + a * 2.85, n1 - a * 2.85])
    return unary_union([sh, nut])


# =====================================================================================================================
def build():
    P = []
    tc = {}            # код -> деталь

    def add(p):
        P.append(p); tc[p.code] = p; return p

    # ------------------------------------------------------------------ скоба плеча (передняя левая), 4 шт. на собаку
    yTI, yBP, yEP, yTO = YS['TI'], YS['BP'], YS['EP'], YS['TO']
    shy = SH_Y
    plate_yz = unary_union([box(25, -14, 53, 20), box(30, 20, 53, BRK_Z[1]), box(53, 20, yBP[0] + 1, BRK_Z[1]),
                            box(yBP[0], BRK_Z[0], yEP[1], BRK_Z[1])])
    plate_yz = plate_yz.buffer(-3, join_style='mitre').buffer(3, quad_segs=6)
    top_tabs = tabs((36, BRK_Z[1]), (70, BRK_Z[1]), (0, 1), [8, 27], 10, T)
    for i, (code, xs, nm) in enumerate((('С1', P1X, 'на качалке плечевого серво'), ('С2', P2X, 'с подшипником оси плеча'))):
        for L in range(2):
            x0 = xs[0] + L * T
            poly = unary_union([plate_yz, top_tabs])
            if i == 0:
                poly = poly.difference(disc(4.0, (shy, 0)))                         # доступ к винту качалки
            else:
                poly = poly.difference(disc(BEAR_D / 2, (shy, 0)))                  # подшипник F625zz
            add(px(f'{code}{"аб"[L]}', f'Скоба плеча {nm}, слой {L + 1}', poly, x0, x0 + T, 'bracket', 4,
                   note='качалку прикрутить 4 винтами M3 — отверстия сверлить по качалке' if i == 0 else 'подшипник запрессовать заподлицо с гранью к торцу корпуса'))
    # верхняя перемычка скобы
    tp = box(P1X[0], 30, P2X[1], 73).buffer(-2, join_style='mitre').buffer(2, quad_segs=4)
    p = add(pz('С3', 'Скоба плеча: верхняя перемычка', tp, BRK_Z[1], BRK_Z[1] + T, 'bracket', 4))
    for c in ('С1а', 'С1б', 'С2а', 'С2б'):
        tc[c].tabs_into.append('С3')
    # держатель серво бедра: стенка с ушками (верх/низ окна) и задняя стенка с гайкой оси
    win_lo, win_hi = -10.1 - CLR, 30.4 + CLR                   # корпус серво бедра по Z (вал внизу корпуса)
    holes_z = [-14.6, 34.9]
    for code, z0, z1, tz in (('С4', win_hi, BRK_Z[1], (win_hi + 2.5, BRK_Z[1] - 2.5)), ('С5', BRK_Z[0], win_lo, (BRK_Z[0] + 2.5, win_lo - 2.5))):
        body_ = box(P1X[1], z0, P2X[0], z1)
        t = unary_union([box(P1X[0], tz[0], P1X[1], tz[1]), box(P2X[0], tz[0], P2X[1], tz[1])])
        poly = unary_union([body_, t])
        for hz in holes_z:
            for dx in (-5, 5):
                if z0 < hz < z1:
                    poly = poly.difference(disc(HOLE_M4 / 2, (HIP_X + dx, hz)))
        for L in range(2):
            y0 = yEP[0] + L * T
            add(py(f'{code}{"аб"[L]}', f'Скоба плеча: планка под ушки серво бедра ({"верх" if code == "С4" else "низ"}), слой {L + 1}',
                   poly, y0, y0 + T, 'bracket', 4))
    for L, nm in enumerate(('с гайкой M5', 'наружный')):
        y0 = yBP[1] - (L + 1) * T
        bp = unary_union([box(P1X[1], BRK_Z[0], P2X[0], BRK_Z[1]),
                          box(P1X[0], -17, P1X[1], -5), box(P2X[0], -17, P2X[1], -5),
                          box(P1X[0], 20, P1X[1], 34), box(P2X[0], 20, P2X[1], 34)])
        bp = bp.difference(hexagon(NUT_M5_AF, (HIP_X, 0), 30) if L == 0 else disc(HOLE_M5 / 2, (HIP_X, 0)))
        add(py(f'С6{"аб"[L]}', f'Скоба плеча: задняя стенка держателя серво бедра, слой {nm}', bp, y0, y0 + T, 'bracket', 4,
               note='гайку M5 вложить в шестигранник' if L == 0 else ''))
    for c in ('С4а', 'С4б', 'С5а', 'С5б', 'С6а', 'С6б'):
        for w in ('С1а', 'С1б', 'С2а', 'С2б'):
            tc[c].tabs_into.append(w)

    # ------------------------------------------------------------------ бедро
    stad = unary_union([disc(17, (HIP_X, 0)), disc(17, (HIP_X, KZ)), box(HIP_X - 17, KZ, HIP_X + 17, 0)])
    BR_X = (HIP_X - 17, HIP_X - 17 + 2 * T)
    BR_Z = (-78.0, -46.0)
    tslot_z = [BR_Z[0] + 7, BR_Z[1] - 7]
    for L in range(2):
        y0 = yTI[0] + L * T
        poly = stad.difference(disc(BEAR_D / 2, (HIP_X, 0))).difference(disc(BEAR_D / 2, (HIP_X, KZ)))
        add(py(f'Б1{"аб"[L]}', f'Бедро внутреннее, слой {L + 1} (подшипники)', poly, y0, y0 + T, 'thigh', 4,
               note='подшипники запрессовать заподлицо с внутренней гранью (к серво)'))
    for L in range(2):
        y0 = yTO[0] + L * T
        poly = stad.difference(disc(4.0, (HIP_X, 0))).difference(disc(4.0, (HIP_X, KZ)))
        for z in tslot_z:
            poly = poly.difference(disc(HOLE_M3 / 2, ((BR_X[0] + BR_X[1]) / 2, z)))
        add(py(f'Б2{"аб"[L]}', f'Бедро наружное, слой {L + 1} (качалки)', poly, y0, y0 + T, 'thigh', 4,
               note='качалки бедра и колена — 4 винта M3 каждая, отверстия сверлить по качалке'))
    for L in range(2):
        x0 = BR_X[0] + L * T
        br = unary_union([box(yTI[1], BR_Z[0], yTO[0], BR_Z[1]),
                          tabs((yTI[1], BR_Z[0]), (yTI[1], BR_Z[1]), (-1, 0), [8, 24], 8, 2 * T)])
        for z in tslot_z:
            br = br.difference(tslot((yTO[0], z), (-1, 0), (0, 1)))
        add(px(f'Б3{"аб"[L]}', f'Бедро: задняя перемычка, слой {L + 1}', br, x0, x0 + T, 'thigh', 4,
               note='вклеить в внутреннее бедро; наружное — на 2 болта M3x16 с гайками в Т-пазах'))
    for c in ('Б3а', 'Б3б'):
        tc[c].tabs_into += ['Б1а', 'Б1б']

    # ------------------------------------------------------------------ голень
    half = P2X[1] - HIP_X                     # 18.4
    foot_c = FOOT_BOT + half
    shin = unary_union([box(HIP_X - half, foot_c, HIP_X + half, SHIN_TOP), disc(half, (HIP_X, foot_c))])
    shin = shin.buffer(-3, join_style='mitre').buffer(3, quad_segs=6).union(box(HIP_X - half, foot_c, HIP_X + half, SHIN_TOP - 3))
    light = rbox(HIP_X - 6.4, foot_c + 26, HIP_X + 6.4, KZ - 44, 5)          # облегчение
    W_Y = (YS['BP'][1], YS['EP'][0])           # стенки голени между внутренней и наружной пластинами
    WALL_Z = (foot_c + 16, SHIN_TOP)
    s_win = box(P1X[1], KZ - 30.4 - CLR, P2X[0], KZ + 10.1 + CLR)
    for L, nm in enumerate(('наружный', 'с гайкой M5')):
        y0 = YS['BP'][0] + L * T
        poly = shin.difference(light)
        poly = poly.difference(disc(HOLE_M5 / 2, (HIP_X, KZ)) if L == 0 else hexagon(NUT_M5_AF, (HIP_X, KZ), 30))
        add(py(f'Г1{"аб"[L]}', f'Голень внутренняя, слой {nm}', poly, y0, y0 + T, 'shin', 4,
               note='гайку M5 вложить в шестигранник' if L == 1 else ''))
    for L in range(2):
        y0 = YS['EP'][0] + L * T
        poly = shin.difference(light).difference(s_win)
        for hx, hz in SV_HOLES:
            poly = poly.difference(disc(HOLE_M4 / 2, (HIP_X + hz, KZ + hx)))
        add(py(f'Г2{"аб"[L]}', f'Голень наружная, слой {L + 1} (окно серво колена)', poly, y0, y0 + T, 'shin', 4))
    for i, (code, xs) in enumerate((('Г3', P1X), ('Г4', P2X))):
        xw = (xs[1] - T, xs[1]) if i == 0 else (xs[0], xs[0] + T)
        wall = box(W_Y[0], WALL_Z[0], W_Y[1], WALL_Z[1])
        wall = unary_union([wall,
                            tabs((W_Y[0], WALL_Z[0]), (W_Y[0], WALL_Z[1]), (-1, 0), [12, 52, 92], 9, 2 * T),
                            tabs((W_Y[1], WALL_Z[0]), (W_Y[1], WALL_Z[1]), (1, 0), [12, 40], 9, 2 * T),
                            tabs((W_Y[1], WALL_Z[1] - 9), (W_Y[1], WALL_Z[1] - 1), (1, 0), [4], 7, 2 * T)])
        add(px(code, f'Голень: стенка {"задняя" if i == 0 else "передняя"}', wall, xw[0], xw[1], 'shin', 4))
        tc[code].tabs_into += ['Г1а', 'Г1б', 'Г2а', 'Г2б']
    filler = unary_union([box(HIP_X - half, foot_c, HIP_X + half, WALL_Z[0] - 0.5), disc(half, (HIP_X, foot_c))])
    nfill = int(round((W_Y[1] - W_Y[0]) / T))
    for k in range(nfill):
        y0 = W_Y[0] + k * T
        add(py(f'Г5' + ('' if k == 0 else f'.{k + 1}'), 'Голень: вкладыш стопы', filler, y0, y0 + T, 'shin', 4))

    # ------------------------------------------------------------------ корпус (передняя половина + общие детали)
    bw, lw, lz = BODY_W, LOW_W, LOW_Z
    # переборка с плечевыми серво (2 слоя), 2 шт. переборки; ниже LOW_Z корпус уже — место бедру при наклоне плеча внутрь
    bi = unary_union([box(-bw, lz, bw, TOP_Z[0]), box(-lw, BOT_Z[1], lw, lz),
                      tabs((-lw, BOT_Z[1]), (lw, BOT_Z[1]), (0, -1), [10, 2 * lw - 10], 10, T)])
    for s in (1, -1):
        bi = bi.difference(box(s * SH_Y - 10.1 - CLR, -10.1 - CLR, s * SH_Y + 10.1 + CLR, 30.4 + CLR))
        for hx, hy in SV_HOLES:
            bi = bi.difference(disc(HOLE_M4 / 2, (s * SH_Y + hy, -hx)))
        bi = bi.difference(rbox(s * 21 - 5, -6, s * 21 + 5, 12, 3))                  # провода серво ног
        bi = bi.difference(rbox(s * 33 - 5, BOT_Z[1] + 5, s * 33 + 5, lz - 4, 3))    # провода под полкой
        bi = bi.difference(tslot((s * 18, TOP_Z[0]), (0, -1), (1, 0)))
    bi = bi.difference(box(-24, BOT_Z[1] - 5, 24, DECK_Z[0] - 2))          # проход аккумулятора
    bi = bi.difference(disc(8, (0, 22)))                                     # провода, шлейф камеры
    for L in range(2):
        x0 = BIX[0] + L * T
        add(px(f'К1{"аб"[L]}', f'Переборка плечевых серво, слой {L + 1}', bi, x0, x0 + T, 'body', 2,
               note='серво вставлять изнутри корпуса, ушки — к этой переборке'))
        add(px(f'К1{"аб"[L]}*', 'задняя (та же деталь)', bi, -x0 - T, -x0, 'body', 0))     # только для пазов и сборки
    # торцевая переборка (2 слоя): оси плеч
    ew = END_W
    bo = unary_union([box(-ew, lz, ew, TOP_Z[0]), box(-(lw - T), BOT_Z[1], lw - T, lz),
                      tabs((-(lw - T), BOT_Z[1]), (lw - T, BOT_Z[1]), (0, -1), [12, lw - T, 2 * (lw - T) - 12], 10, T)])
    for s in (1, -1):
        bo = bo.difference(disc(HOLE_M5 / 2, (s * SH_Y, 0)))
    bo = bo.difference(tslot((0, TOP_Z[0]), (0, -1), (1, 0)))
    cam = bo.difference(box(-4.75, -4.75, 4.75, 4.75))
    for hy, hz in ((-10.5, 9.93), (10.5, 9.93), (-10.5, -2.57), (10.5, -2.57)):
        cam = cam.difference(disc(1.1, (hy, hz)))
    for L in range(2):
        x0 = BOX[0] + L * T
        add(px(f'К2{"аб"[L]}', f'Торец передний, слой {L + 1} (камера)', cam, x0, x0 + T, 'body', 1))
        add(px(f'К3{"аб"[L]}', f'Торец задний, слой {L + 1}', bo, -x0 - T, -x0, 'body', 1))
    # борта (над полкой)
    side = box(-BIX[0], DECK_Z[1], BIX[0], TOP_Z[0])
    h = TOP_Z[0] - DECK_Z[1]
    side = unary_union([side, tabs((-BIX[0], DECK_Z[1]), (-BIX[0], TOP_Z[0]), (-1, 0), [12, h - 12], 10, 2 * T),
                        tabs((BIX[0], DECK_Z[1]), (BIX[0], TOP_Z[0]), (1, 0), [12, h - 12], 10, 2 * T),
                        tabs((-BIX[0], DECK_Z[1]), (BIX[0], DECK_Z[1]), (0, -1), [20, 57.6, 95], 12, T)])
    side_l = side.difference(box(-9.6, 26 - 6.6, 9.6, 26 + 6.6))   # выключатель RF1 19.2x13.2
    add(py('К4', 'Борт левый (выключатель)', side_l, bw - T, bw, 'body', 1))
    add(py('К5', 'Борт правый', side, -bw, -bw + T, 'body', 1))
    # нижние борта (отсек аккумулятора)
    lo = box(-50, BOT_Z[1], 50, DECK_Z[0])
    lo = unary_union([lo, tabs((-50, DECK_Z[0]), (50, DECK_Z[0]), (0, 1), [20, 80], 12, T),
                      tabs((-50, BOT_Z[1]), (50, BOT_Z[1]), (0, -1), [20, 80], 12, T)])
    add(py('К9', 'Нижний борт (отсек аккумулятора)', lo, lw - T, lw, 'body', 2))
    add(py('К9*', 'нижний борт правый (та же деталь)', lo, -lw, -lw + T, 'body', 0))
    # дно
    bot = box(-BOX[1], -lw, BOX[1], lw)
    for sx in (1, -1):
        for sy in (1, -1):
            bot = bot.difference(rbox(sx * 25 - 12, sy * 30 - 2.2, sx * 25 + 12, sy * 30 + 2.2, 1.5))   # ремешок аккумулятора
    add(pz('К6', 'Дно', bot, BOT_Z[0], BOT_Z[1], 'body', 1))
    # крышка (съёмная): широкая над корпусом, узкая над скобами; LCD сверху сзади, PCA9685 снизу
    top = unary_union([box(-BIX[1], -bw, BIX[1], bw), box(-BOX[1], -SPINE_W, BOX[1], SPINE_W)])
    for sx in (1, -1):
        for sy in (1, -1):
            top = top.difference(disc(1.3, (sx * 27.95, sy * 9.5)))                 # PCA9685 (55.9x19) снизу на стойках
            top = top.difference(disc(1.6, (-32 + sx * 15.5, sy * 37.5)))           # LCD 16x2 (75x31) сверху на стойках
    top = top.difference(rbox(-37, 20, -27, 32, 3))                                  # провода LCD
    for x in (BIX[0] + T, -(BIX[0] + T)):
        for s in (1, -1):
            top = top.difference(disc(HOLE_M3 / 2, (x, s * 18)))
    for x in (BOX[0] + T, -(BOX[0] + T)):
        top = top.difference(disc(HOLE_M3 / 2, (x, 0)))
    add(pz('К7', 'Крышка (съёмная, 6 болтов M3x16)', top, TOP_Z[0], TOP_Z[1], 'body', 1))
    # полка электроники = пол верхнего отсека
    deck = box(-BIX[0], -bw, BIX[0], bw)
    for sx in (1, -1):                         # ушки плечевых серво опускаются ниже полки
        for sy in (1, -1):
            deck = deck.difference(box(sx * (BIX[0] - 3.2) - 50 * (sx < 0), sy * SH_Y - 10.6, sx * (BIX[0] - 3.2) + 50 * (sx > 0), sy * SH_Y + 10.6))
    deck = unary_union([deck, tabs((-BIX[0], -bw), (-BIX[0], bw), (-1, 0), [bw - 14, bw + 14], 10, 2 * T),
                        tabs((BIX[0], -bw), (BIX[0], bw), (1, 0), [bw - 14, bw + 14], 10, 2 * T)])
    for hx in (-39, 19):
        for hy in (-24.5, 24.5):
            deck = deck.difference(disc(1.4, (hx, hy)))                              # Raspberry Pi 58x49
    for s in (1, -1):
        deck = deck.difference(rbox(s * 50 - 4.5, -15, s * 50 + 4.5, 15, 3))      # провода вниз
        deck = deck.difference(rbox(-15, s * 33 - 4, 15, s * 33 + 4, 3))
    add(pz('К8', 'Полка электроники (Raspberry Pi)', deck, DECK_Z[0], DECK_Z[1], 'body', 1))
    for c in ('К1а', 'К1б', 'К1а*', 'К1б*', 'К2а', 'К2б', 'К3а', 'К3б', 'К9', 'К9*'):
        tc[c].tabs_into.append('К6')
    for c in ('К4', 'К5'):
        tc[c].tabs_into += ['К1а', 'К1б', 'К1а*', 'К1б*', 'К8']
    for c in ('К9', 'К9*'):
        tc[c].tabs_into.append('К8')
    tc['К8'].tabs_into += ['К1а', 'К1б', 'К1а*', 'К1б*']
    # задняя переборка с серво = та же деталь К1 (зеркально), шипы бортов и полки в неё — пазы режутся одинаково

    # пазы под шипы, косточки в углах
    cut_slots(P)
    for p in P:
        if p.dogbone:
            p.poly = dogbone(p.poly)
    return P


def cut_slots(parts):
    by = {p.code: p for p in parts}
    for A in parts:
        for bc in A.tabs_into:
            B = by[bc]
            g = np.array([A.e1 @ B.n, A.e2 @ B.n])
            if np.linalg.norm(g) < 1e-6:
                continue
            c0 = (A.O - B.O) @ B.n
            h = B.thick / 2 - EPS
            gn = g / np.linalg.norm(g); t = np.array([-gn[1], gn[0]])
            p0 = -c0 * g / (g @ g); w = h / np.linalg.norm(g)
            band = Polygon([p0 - gn * w - t * 2e3, p0 - gn * w + t * 2e3, p0 + gn * w + t * 2e3, p0 + gn * w - t * 2e3])
            inter = A.poly.intersection(band)
            for c in getattr(inter, 'geoms', [inter]):
                if c.is_empty or c.area < 0.5 or c.geom_type != 'Polygon':
                    continue
                Pw = A.w(np.array(c.exterior.coords))
                Pw = np.concatenate([Pw + A.n * A.thick / 2, Pw - A.n * A.thick / 2])
                slot = Polygon(B.uv(Pw)).convex_hull.intersection(B.poly)
                if slot.area > 0.5:
                    B.poly = B.poly.difference(slot.buffer(0.05, join_style='mitre'))


def dogbone(poly, r=TOOL_R):
    """В каждом вогнутом для материала угле — круглая выборка радиусом фрезы, чтобы шип/серво/гайка садились до конца."""
    cuts = []
    for g in getattr(poly, 'geoms', [poly]):
        inner = g.buffer(-1e-4)
        for ring in [g.exterior] + list(g.interiors):
            C = np.array(ring.coords)[:-1]
            n = len(C)
            for i in range(n):
                a, b, c = C[i - 1], C[i], C[(i + 1) % n]
                e1, e2 = a - b, c - b
                if np.linalg.norm(e1) < 0.8 or np.linalg.norm(e2) < 0.8:
                    continue
                e1, e2 = e1 / np.linalg.norm(e1), e2 / np.linalg.norm(e2)
                ang = np.degrees(np.arccos(np.clip(e1 @ e2, -1, 1)))      # угол между рёбрами (меньший клин)
                if ang > 130:
                    continue
                u = unit(e1 + e2)                                           # в меньший клин
                if inner.contains(Point(b + u * 0.3)):
                    continue                                                # там материал — наружный угол, фреза его обходит
                cuts.append(disc(r, b + u * r))
    return poly.difference(unary_union(cuts)) if cuts else poly


# =====================================================================================================================
# Экземпляры на собаке: зеркала и переносы. Возвращает [(part, M4, link, leg)] для позы в нуле.
def S(sx=1, sy=1, dx=0.0):
    M = np.diag([sx, sy, 1.0, 1.0]); M[0, 3] = dx; return M


LEGS = {'FL': (1, 1), 'FR': (1, -1), 'RL': (-1, 1), 'RR': (-1, -1)}


def instances(parts):
    out = []
    for p in parts:
        if p.link == 'body':
            out.append((p, S(1, 1), 'body', None))
            continue
        for leg, (fx, sy) in LEGS.items():
            if p.link == 'bracket':
                M = S(fx, sy)
            else:                                  # бедро и голень не зеркалятся по X (колени у всех назад)
                M = S(1, sy, dx=0 if fx > 0 else -2 * HIP_X)
            out.append((p, M, p.link, leg))
    return out


def rot_axis(axis, ang, c):
    axis = unit(axis); x, y, z = axis; cs, sn = np.cos(ang), np.sin(ang)
    R = np.array([[cs + x * x * (1 - cs), x * y * (1 - cs) - z * sn, x * z * (1 - cs) + y * sn],
                  [y * x * (1 - cs) + z * sn, cs + y * y * (1 - cs), y * z * (1 - cs) - x * sn],
                  [z * x * (1 - cs) - y * sn, z * y * (1 - cs) + x * sn, cs + z * z * (1 - cs)]])
    M = np.eye(4); M[:3, :3] = R; M[:3, 3] = np.asarray(c) - R @ np.asarray(c); return M


def leg_pose(leg, sh=0.0, hip=0.0, knee=0.0):
    """4x4 для звеньев ноги (как в URDF: плечо вокруг +X, бедро и колено вокруг +Y)."""
    fx, sy = LEGS[leg]
    hx = fx * HIP_X
    Ms = rot_axis((1, 0, 0), sh, (0, sy * SH_Y, 0))
    Mh = Ms @ rot_axis((0, 1, 0), hip, (hx, 0, 0))
    Mk = Mh @ rot_axis((0, 1, 0), knee, (hx, 0, KZ))
    return {'body': np.eye(4), 'bracket': Ms, 'thigh': Mh, 'shin': Mk}


if __name__ == '__main__':
    print('Y-стек:', {k: (tuple(round(x, 2) for x in v) if isinstance(v, tuple) else round(v, 2)) for k, v in YS.items()})
    print('X: P1', P1X, 'P2', P2X, 'BI', BIX, 'BO', BOX, 'плечевой серво: верх корпуса', SH_CASE_TOP)
    ps = build()
    tot = 0
    for p in ps:
        a = p.poly.area; tot += a * p.qty
        b = p.poly.bounds
        if not p.qty: continue
        print(f'{p.code:7s} x{p.qty:<2d} {p.link:8s} {b[2]-b[0]:6.1f} x {b[3]-b[1]:6.1f}  {p.poly.geom_type:12s} {p.title}')
    print('площадь деталей, м²:', round(tot / 1e6, 3), ' масса фанеры ~', round(tot / 1e6 * 0.004 * 650 * 1000), 'г')
