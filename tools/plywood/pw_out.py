"""Выходные файлы фанерной версии: DXF для фрезера, PDF «что нужно», PDF «раскрой, модель, сборка».
python pw_out.py [ширина_стола высота_стола]   (по умолчанию 600 400 мм) -> ../../plywood/
"""
import os, sys, math, numpy as np, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import PathPatch, FancyBboxPatch
from matplotlib.path import Path
from shapely.geometry import box, Polygon, Point
from shapely import affinity
import ezdxf
import pw_geom as G

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '../cardboard'))
import cb_render as R

plt.rcParams['pdf.fonttype'] = 42
plt.rcParams['font.family'] = 'DejaVu Sans'
MM = 1 / 25.4
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '../../plywood'))
BED = (float(sys.argv[1]), float(sys.argv[2])) if len(sys.argv) > 2 else (600.0, 400.0)
GAP = 8.0                    # между деталями на листе (фреза 3.175 + запас)
INK = '#1d1d1f'
COL = {'body': '#E3BF83', 'bracket': '#D39A55', 'thigh': '#C98A4B', 'shin': '#B97C44'}
LINK_RU = {'body': 'корпус', 'bracket': 'скоба плеча', 'thigh': 'бедро', 'shin': 'голень'}

PARTS = G.build()
BY = {p.code: p for p in PARTS}


def test_part():
    """Пробная деталь: подогнать посадки до раскроя всего листа."""
    t = box(0, 0, 110, 40)
    t = t.difference(box(6, 6, 6 + 3.8, 20)).difference(box(16, 6, 16 + 4.0, 20)).difference(box(26, 6, 26 + 4.2, 20))
    for i, d in enumerate((15.8, 16.0, 16.2)):
        t = t.difference(G.disc(d / 2, (44 + i * 19, 15)))
    for i, af in enumerate((7.9, 8.1, 8.3)):
        t = t.difference(G.hexagon(af, (44 + i * 19, 32), 30))
    for i, d in enumerate((G.HOLE_M3, G.HOLE_M4, G.HOLE_M5)):
        t = t.difference(G.disc(d / 2, (10 + i * 10, 32)))
    p = G.Part('ТЕСТ', 'Пробная деталь: пазы 3.8/4.0/4.2, подшипник Ø15.8/16/16.2, гайка M5 7.9/8.1/8.3, отверстия M3/M4/M5',
               G.dogbone(t), (0, 0, 0), (1, 0, 0), (0, 1, 0), 'test', 1)
    return p


# ===================================================================================== DXF и раскладка
def unique_parts():
    """Детали к резке: (деталь, кол-во). Вкладыши стопы Г5.* — одна деталь."""
    out, seen = [], {}
    for p in PARTS:
        if not p.qty:
            continue
        key = p.code.split('.')[0]
        if key in seen:
            seen[key][1] += p.qty
            continue
        seen[key] = [p, p.qty]
        out.append(seen[key])
    return [(p, q) for p, q in out]


def flat(p):
    """Контур в плоскости листа: длинная сторона горизонтально, начало в (0,0)."""
    g = p.poly
    mrr = np.array(g.minimum_rotated_rectangle.exterior.coords)
    e0, e1 = mrr[1] - mrr[0], mrr[2] - mrr[1]
    e = e0 if np.linalg.norm(e0) >= np.linalg.norm(e1) else e1
    ang = math.degrees(math.atan2(e[1], e[0]))
    b = g.bounds
    if abs((ang + 90) % 180 - 90) < 2 or (b[2] - b[0]) >= (b[3] - b[1]):
        ang = 0 if (b[2] - b[0]) >= (b[3] - b[1]) else 90
    g = affinity.rotate(g, -ang, origin=(0, 0))
    b = g.bounds
    return affinity.translate(g, -b[0], -b[1])


def pack(items, W, H, gap):
    """Лучшая из нескольких укладок полками (меньше листов, плотнее первый)."""
    best = None
    for key in (lambda it: -it[1].bounds[3], lambda it: -it[1].area, lambda it: -it[1].bounds[2], lambda it: -(it[1].bounds[2] * it[1].bounds[3])):
        for rot in (False, True):
            its = [(c, affinity.translate(affinity.rotate(g, 90, origin=(0, 0)), g.bounds[3], 0) if rot and g.bounds[3] < H * 0.45 and g.bounds[2] > g.bounds[3] * 2.5 else g) for c, g in items]
            r = pack1(sorted(its, key=key), W, H, gap)
            score = (len(r), -sum(g.area for _, g in r[0]))
            if best is None or score < best[0]:
                best = (score, r)
    return best[1]


def pack1(items, W, H, gap):
    """Skyline (снизу-слева) по габаритам, с поворотом на 90°: items [(code, geom)] -> листы."""
    sheets, rest = [], list(items)
    while rest:
        sky = [(0.0, W, 0.0)]                       # (x, ширина, высота уровня)
        placed, left = [], []
        for code, g in rest:
            best = None
            for rot in (0, 1):
                gg = g if not rot else affinity.translate(affinity.rotate(g, 90, origin=(0, 0)), g.bounds[3], 0)
                w, h = gg.bounds[2] + gap, gg.bounds[3] + gap
                for i in range(len(sky)):
                    x = sky[i][0]
                    if x + w > W - gap + 1e-6:
                        continue
                    y, j, acc = 0.0, i, 0.0
                    while acc < w - 1e-6 and j < len(sky):
                        y = max(y, sky[j][2]); acc += sky[j][1]; j += 1
                    if acc < w - 1e-6 or y + h > H - gap + 1e-6:
                        continue
                    if best is None or (y + h, x) < (best[0], best[1]):
                        best = (y + h, x, y, w, h, gg)
            if best is None:
                left.append((code, g)); continue
            top, x, y, w, h, gg = best
            placed.append((code, affinity.translate(gg, x + gap, y + gap)))
            ns, xe = [], x + w
            for sx, sw, sh_ in sky:                  # обновить линию горизонта
                a0, a1 = sx, sx + sw
                if a1 <= x or a0 >= xe:
                    ns.append((sx, sw, sh_)); continue
                if a0 < x:
                    ns.append((a0, x - a0, sh_))
                if a1 > xe:
                    ns.append((xe, a1 - xe, sh_))
            ns.append((x, w, y + h)); ns.sort()
            m = [ns[0]]
            for seg in ns[1:]:
                if abs(seg[2] - m[-1][2]) < 1e-6 and abs(m[-1][0] + m[-1][1] - seg[0]) < 1e-6:
                    m[-1] = (m[-1][0], m[-1][1] + seg[1], seg[2])
                else:
                    m.append(seg)
            sky = m
        if not placed:
            raise RuntimeError('деталь больше стола: ' + left[0][0])
        sheets.append(placed); rest = left
    return sheets


def rings(g):
    for poly in getattr(g, 'geoms', [g]):
        yield 'outer', np.array(poly.exterior.coords)
        for r in poly.interiors:
            yield 'inner', np.array(r.coords)


def circle_of(pts):
    c = pts[:-1].mean(0); d = np.linalg.norm(pts[:-1] - c, axis=1)
    if len(pts) > 24 and d.std() < 0.01 and d.mean() < 12:
        return c, d.mean()
    return None


def write_dxf(path, placed, W=None, H=None, labels=True):
    doc = ezdxf.new('R2010', setup=True); doc.units = ezdxf.units.MM
    for n, c in (('CUT_INNER', 1), ('CUT_OUTER', 5), ('LABELS_NO_CUT', 3), ('SHEET_NO_CUT', 8)):
        doc.layers.add(n, color=c)
    msp = doc.modelspace()
    if W:
        msp.add_lwpolyline([(0, 0), (W, 0), (W, H), (0, H)], close=True, dxfattribs={'layer': 'SHEET_NO_CUT'})
    for code, g in placed:
        for kind, pts in rings(g):
            c = circle_of(pts) if kind == 'inner' else None
            lay = 'CUT_INNER' if kind == 'inner' else 'CUT_OUTER'
            if c is not None:
                msp.add_circle((float(c[0][0]), float(c[0][1])), float(c[1]), dxfattribs={'layer': lay})
            else:
                msp.add_lwpolyline([(float(x), float(y)) for x, y in pts[:-1]], close=True, dxfattribs={'layer': lay})
        if labels:
            pt = g.representative_point()
            msp.add_text(code.replace('ТЕСТ', 'TEST'), height=3.5, dxfattribs={'layer': 'LABELS_NO_CUT'}).set_placement((pt.x, pt.y))
    doc.saveas(path)


def lat(code):
    tr = {'С': 'S', 'Б': 'B', 'Г': 'G', 'К': 'K', 'а': 'a', 'б': 'b', 'Т': 'T', 'Е': 'E'}
    return ''.join(tr.get(ch, ch) for ch in code)


def make_dxf():
    os.makedirs(os.path.join(ROOT, 'dxf', 'detali'), exist_ok=True)
    items = []
    tp = test_part()
    write_dxf(os.path.join(ROOT, 'dxf', '0_TEST.dxf'), [('TEST', flat(tp))])
    for p, q in unique_parts():
        g = flat(p)
        write_dxf(os.path.join(ROOT, 'dxf', 'detali', f'{lat(p.code.split(".")[0])}_x{q}.dxf'), [(lat(p.code), g)])
        items += [(lat(p.code.split('.')[0]), g)] * q
    sheets = pack(items, BED[0], BED[1], GAP)
    for f in os.listdir(os.path.join(ROOT, 'dxf')):
        if f.startswith('list_'):
            os.remove(os.path.join(ROOT, 'dxf', f))
    for i, sh in enumerate(sheets):
        write_dxf(os.path.join(ROOT, 'dxf', f'list_{i + 1}_{int(BED[0])}x{int(BED[1])}.dxf'), sh, BED[0], BED[1])
    return sheets


# ===================================================================================== 3D-сцена
def solid(poly, z0, z1, title=''):
    return G.Part('·', title, poly, (0, 0, (z0 + z1) / 2), (1, 0, 0), (0, 1, 0), 'x', 0, thick=z1 - z0)


def servo_solids():
    (x0, x1), (y0, y1), (z0, z1) = G.SV_CASE
    case = solid(box(x0, y0, x1, y1), z0, z1)
    ears = solid(box(G.SV_EARS_X[0], y0, G.SV_EARS_X[1], y1), *G.SV_EARS_Z)
    label = solid(box(-27, y0 - 0.2, -2, y1 + 0.2), -30, -14)
    return case, ears


SV_CASE, SV_EARS = servo_solids()
HORN = [solid(G.disc(7), 0, G.HF - 3), solid(G.disc(12.5), G.HF - 3, G.HF)]


def frame(o, xs, ys, zs):
    M = np.eye(4); M[:3, 0], M[:3, 1], M[:3, 2], M[:3, 3] = xs, ys, zs, o; return M


FR_SH = frame((G.SH_CASE_TOP, G.SH_Y, 0), (0, 0, -1), (0, 1, 0), (1, 0, 0))
FR_HIP = frame((G.HIP_X, G.YS['case'][1], 0), (0, 0, -1), (-1, 0, 0), (0, 1, 0))
FR_KNEE = frame((G.HIP_X, G.YS['case'][1], G.KZ), (0, 0, 1), (1, 0, 0), (0, 1, 0))


def elec():
    def bx(lo, hi):
        return solid(box(lo[0], lo[1], hi[0], hi[1]), lo[2], hi[2])
    return [(bx((-47.5, -23.4, G.BOT_Z[1]), (47.5, 23.4, G.BOT_Z[1] + 25)), '#3b6fb6'),
            (bx((-42.5, -28, G.DECK_Z[1] + 5), (42.5, 28, G.DECK_Z[1] + 6.6)), '#1f7a45'),
            (bx((-34, -26, G.DECK_Z[1] + 6.6), (-12, 26, G.DECK_Z[1] + 22)), '#b9bec6'),
            (bx((-31, -12.7, G.TOP_Z[0] - 7.6), (31, 12.7, G.TOP_Z[0] - 6)), '#2a5db0'),
            (bx((-50, -40, G.TOP_Z[1] + 6), (-14, 40, G.TOP_Z[1] + 7.6)), '#2e8b57'),
            (bx((-44, -36, G.TOP_Z[1] + 7.6), (-20, 36, G.TOP_Z[1] + 14)), '#4a5a2a'),
            (bx((G.BOX[1], -12.5, -14), (G.BOX[1] + 1, 12.5, 10)), '#1f7a45'),
            (bx((-22, 27, G.BOT_Z[1]), (23, 37, G.BOT_Z[1] + 27)), '#333842')]


def scene(sh=0.0, hip=0.0, knee=0.0, legs=('FL', 'FR', 'RL', 'RR'), body=True, links=None, only=None, explode=None,
          servos=True, electronics=True, highlight=None):
    """[(part, M, color)]. only — коды деталей; explode — {link: смещение}; highlight — коды (остальное светлее)."""
    items = []
    poses = {leg: G.leg_pose(leg, sh, hip, knee) for leg in G.LEGS}
    ex = explode or {}
    for p, Mi, link, leg in G.instances(PARTS):
        if leg is None and not body:
            continue
        if leg is not None and leg not in legs:
            continue
        if links and link not in links:
            continue
        if only and p.code.split('.')[0].rstrip('*') not in only and p.code not in only:
            continue
        M = (poses[leg][link] if leg else np.eye(4)) @ Mi
        if link in ex:
            M = M.copy(); M[:3, 3] += np.asarray(ex[link][leg] if isinstance(ex[link], dict) else ex[link])
        col = COL[link]
        if highlight is not None and p.code.split('.')[0].rstrip('*') not in highlight:
            col = mix(col, 0.6)
        items.append((p, M, col))
    if servos:
        for leg in legs:
            fx, sy = G.LEGS[leg]
            MB, ML = G.S(fx, sy), G.S(1, sy, dx=0 if fx > 0 else -2 * G.HIP_X)
            P = poses[leg]
            for (fr, base, link, hlink) in ((FR_SH, MB, 'body', 'bracket'), (FR_HIP, MB, 'bracket', 'thigh'), (FR_KNEE, ML, 'shin', 'thigh')):
                if links and link not in links:
                    continue
                if not body and link == 'body':
                    continue
                M = P[link] @ base @ fr
                Mh = P[hlink] @ base @ fr
                if link in ex:
                    M = M.copy(); M[:3, 3] += np.asarray(ex[link][leg] if isinstance(ex[link], dict) else ex[link])
                if hlink in ex:
                    Mh = Mh.copy(); Mh[:3, 3] += np.asarray(ex[hlink][leg] if isinstance(ex[hlink], dict) else ex[hlink])
                items += [(SV_CASE, M, '#2a2d33'), (SV_EARS, M, '#2a2d33')]
                if not links or hlink in links:
                    items += [(h, Mh, '#c9ccd2') for h in HORN]
    if electronics and body and not only:
        items += [(s, np.eye(4), c) for s, c in elec()]
    return items


def mix(h, t):
    c = R.hexrgb(h); c = c * (1 - t) + t
    return '#%02x%02x%02x' % tuple(int(round(v * 255)) for v in c)


def render(items, az=35, el=24, size=(1600, 1100), fit=None):
    img, proj = R.render(items, R.Camera(az, el), *size, fit=fit)
    return img


# ===================================================================================== PDF: раскрой, модель, сборка
W, H = 297, 210


def page(title, sub=None, num=None):
    fig = plt.figure(figsize=(W * MM, H * MM))
    bg = fig.add_axes([0, 0, 1, 1]); bg.set_xlim(0, W); bg.set_ylim(0, H); bg.axis('off')
    x = 10
    if num is not None:
        bg.add_patch(FancyBboxPatch((10, H - 22), 16, 14, boxstyle='round,pad=0,rounding_size=2.5', fc=INK, ec='none'))
        bg.text(18, H - 15, str(num), ha='center', va='center', color='white', fontsize=16, fontweight='bold')
        x = 31
    bg.text(x, H - 13, title, fontsize=16, fontweight='bold', va='center', color=INK)
    if sub:
        bg.text(x, H - 20, sub, fontsize=9, va='center', color='#555')
    bg.text(W - 10, 6, 'Робособака SpotMicro из фанеры 4 мм · раскрой и сборка', fontsize=7, ha='right', color='#999')
    return fig, bg


def img_ax(fig, rect, img):
    ax = fig.add_axes(rect); h, w = img.shape[:2]
    ax.imshow(img, interpolation='lanczos'); ax.set_xlim(0, w); ax.set_ylim(h, 0); ax.axis('off')
    return ax


def text(bg, x, y, lines, fs=9, width=95):
    import textwrap
    lh = fs * 0.3528 * 1.45
    for kind, t in lines:
        if kind == 'h':
            y -= 1.5; bg.text(x, y, t, fontsize=fs + 1.5, fontweight='bold', va='top', color=INK); y -= lh * 1.4; continue
        pre = '•  ' if kind == 'b' else ('⚠  ' if kind == 'w' else '')
        n = int(width / (fs * 0.3528 * 0.58))
        for i, l in enumerate(textwrap.wrap(t, n - len(pre))):
            bg.text(x + (0 if i == 0 else 3.2), y, (pre if i == 0 else '') + l, fontsize=fs, va='top',
                    color='#b03a2e' if kind == 'w' else '#222')
            y -= lh
        y -= lh * 0.3
    return y


def holes_legend(p):
    cnt = {}
    for g in getattr(p.poly, 'geoms', [p.poly]):
        for r in g.interiors:
            c = circle_of(np.array(r.coords))
            if c is not None:
                d = round(2 * c[1], 1); cnt[d] = cnt.get(d, 0) + 1
    names = {16.0: 'подшипник', 3.4: 'M3', 4.4: 'M4', 5.4: 'M5', 8.0: 'доступ к винту качалки', 2.8: 'Pi M2.5', 2.6: 'PCA M2.5',
             3.2: 'LCD M3', 2.2: 'камера M2'}
    return ', '.join(f'Ø{d:g}{" (" + names[d] + ")" if d in names else ""} ×{n}' for d, n in sorted(cnt.items(), reverse=True))


def draw_part(ax, g, x, y, code, qty, title, legend):
    """Деталь 1:1 в мм-координатах страницы, с габаритными размерами."""
    gg = affinity.translate(g, x, y)
    for poly in getattr(gg, 'geoms', [gg]):
        verts, codes = [], []
        for ring in [poly.exterior] + list(poly.interiors):
            c = np.array(ring.coords); verts += list(c); codes += [Path.MOVETO] + [Path.LINETO] * (len(c) - 2) + [Path.CLOSEPOLY]
        ax.add_patch(PathPatch(Path(verts, codes), fc='#f0dcb4', ec='#5a3d1a', lw=0.5))
    b = gg.bounds
    kw = dict(arrowprops=dict(arrowstyle='<->', lw=0.5, color='#555', shrinkA=0, shrinkB=0))
    ax.annotate('', (b[0], b[1] - 3), (b[2], b[1] - 3), **kw)
    ax.text((b[0] + b[2]) / 2, b[1] - 5, f'{b[2] - b[0]:.1f}', ha='center', va='top', fontsize=5, color='#333')
    ax.annotate('', (b[2] + 4, b[1]), (b[2] + 4, b[3]), **kw)
    ax.text(b[2] + 6, (b[1] + b[3]) / 2, f'{b[3] - b[1]:.1f}', ha='left', va='center', fontsize=5, color='#333', rotation=90)
    ax.text(b[0], b[3] + 2, f'{code}  ×{qty}', fontsize=6.5, fontweight='bold', va='bottom', color=INK)


def parts_pages(pdf):
    ups = unique_parts() + [(test_part(), 1)]
    K = 2.0                                     # масштаб 1:2
    AW, AH = 277 * K, 168 * K
    items = [(p.code.split('.')[0], flat(p)) for p, q in ups]
    qty = {p.code.split('.')[0]: q for p, q in ups}
    ttl = {p.code.split('.')[0]: p for p, q in ups}
    sheets = pack(items, AW, AH, 22)
    for i, sh in enumerate(sheets):
        fig, bg = page(f'Детали (масштаб 1:2) — лист {i + 1} из {len(sheets)}',
                       'Размеры — габарит детали, мм. Резать по DXF (папка dxf), эта страница — для проверки и подписи деталей.')
        ax = fig.add_axes([10 / W, 18 / H, 277 / W, 168 / H]); ax.set_xlim(0, AW); ax.set_ylim(0, AH); ax.set_aspect('equal'); ax.axis('off')
        for code, g in sh:
            draw_part(ax, g, 0, 0, code, qty[code], ttl[code].title, '')
        y = 14
        leg = [f'{c}: {ttl[c].title}' + (f'; {holes_legend(ttl[c])}' if holes_legend(ttl[c]) else '') for c, _ in sh]
        for k in range(0, len(leg), 6):
            bg.text(10 + (k // 6) * 140, 16, '\n'.join(leg[k:k + 6]), fontsize=4.6, va='top', color='#333', linespacing=1.2)
        pdf.savefig(fig); plt.close(fig)
    return len(sheets)


def sheet_pages(pdf, sheets):
    for i, sh in enumerate(sheets):
        fig, bg = page(f'Раскладка на стол станка {int(BED[0])}×{int(BED[1])} мм — лист {i + 1} из {len(sheets)}',
                       f'Файл dxf/list_{i + 1}_{int(BED[0])}x{int(BED[1])}.dxf. Слои: CUT_INNER — сначала, CUT_OUTER — потом; LABELS и SHEET не резать.')
        s = min(270 / BED[0], 165 / BED[1])
        ax = fig.add_axes([10 / W, 18 / H, BED[0] * s / W, BED[1] * s / H]); ax.set_xlim(0, BED[0]); ax.set_ylim(0, BED[1]); ax.set_aspect('equal'); ax.axis('off')
        ax.add_patch(plt.Rectangle((0, 0), BED[0], BED[1], fc='#faf6ee', ec='#999', lw=0.6))
        for code, g in sh:
            for poly in getattr(g, 'geoms', [g]):
                verts, codes = [], []
                for ring in [poly.exterior] + list(poly.interiors):
                    c = np.array(ring.coords); verts += list(c); codes += [Path.MOVETO] + [Path.LINETO] * (len(c) - 2) + [Path.CLOSEPOLY]
                ax.add_patch(PathPatch(Path(verts, codes), fc='#e9c98f', ec='#5a3d1a', lw=0.3))
            pt = g.representative_point(); ax.text(pt.x, pt.y, code, fontsize=4.5, ha='center', va='center')
        pdf.savefig(fig); plt.close(fig)


def stand():
    return dict(sh=0.0, hip=np.radians(43), knee=np.radians(-86))


def make_model_pdf(sheets):
    path = os.path.join(ROOT, '2_raskroy_model_sborka.pdf')
    with PdfPages(path) as pdf:
        # 1. общий вид
        fig, bg = page('Робособака SpotMicro из фанеры 4 мм', 'Точная модель: суставы и длины звеньев как в URDF mike4192 — программа подходит без изменений.')
        img = render(scene(**stand()), 35, 22, (1500, 1050))
        img_ax(fig, [0.0, 0.08, 0.64, 0.80], img)
        img2 = render(scene(**stand()), 0, 0, (900, 600))
        img_ax(fig, [0.63, 0.50, 0.36, 0.36], img2)
        text(bg, 190, 100, [
            ('h', 'Размеры'), ('b', 'Длина корпуса 241 мм, ширина по лапам 283 мм, корпус 110 мм.'),
            ('b', 'Между осями лап 186 мм, плечо 55 мм, бедро 107.5 мм, голень 130 мм — как у оригинала.'),
            ('b', 'Высота в стойке ≈ 240 мм.'),
            ('h', 'Детали'), ('b', f'{sum(q for p, q in unique_parts())} деталей из фанеры 4 мм, {len(sheets)} листа на стол {int(BED[0])}×{int(BED[1])} мм.'),
            ('b', 'Фанера ≈ 1.05 кг, вся собака ≈ 2.3 кг.'),
            ('h', 'Подвижность (проверено в 3D)'), ('b', 'Плечо: наружу до 31°, внутрь до 20°.'), ('b', 'Бедро: от −45° до +90°. Колено: до −140°.'),
        ], fs=8.5, width=100)
        pdf.savefig(fig); plt.close(fig)
        print('page 1', flush=True)
        # 2. узел лапы
        fig, bg = page('Как устроен сустав', 'Один и тот же узел в плече, бедре и колене.')
        it = scene(**stand(), legs=('FL',), body=False, electronics=False)
        img = render(it, 60, 18, (1300, 1100)); img_ax(fig, [0.0, 0.06, 0.55, 0.85], img)
        it = scene(0, 0, 0, legs=('FL',), body=False, electronics=False,
                   explode={'thigh': (0, 60, 0), 'shin': (0, 25, -50)})
        img = render(it, 70, 15, (1000, 1100)); img_ax(fig, [0.50, 0.30, 0.30, 0.62], img)
        text(bg, 235, 190, [
            ('h', 'Сустав'),
            ('b', 'Серво сидит в окне по размеру корпуса, ушки на 4 болтах M4 к двойной пластине (8 мм).'),
            ('b', 'Вал → металлическая качалка 25T → наружная пластина звена (4 винта M3).'),
            ('b', 'Напротив вала — ось M5 и подшипник F625zz: звено держится с двух сторон.'),
            ('h', 'Цвета'), ('b', 'светлый — корпус'), ('b', 'скоба плеча'), ('b', 'бедро'), ('b', 'голень (темнее)'),
        ], fs=7.6, width=55)
        pdf.savefig(fig); plt.close(fig)
        print('page 2', flush=True)
        steps(pdf)
        parts_pages(pdf)
        sheet_pages(pdf, sheets)
    return path


def steps(pdf):
    S = [
        ('Корпус', 'Склеить «на сухую», проверить, потом ПВА в пазы',
         dict(legs=(), servos=False, electronics=False, only=['К1а', 'К1б', 'К1а*', 'К1б*', 'К2а', 'К2б', 'К3а', 'К3б', 'К4', 'К5', 'К6', 'К8', 'К9', 'К9*']),
         [('b', 'Дно К6 → нижние борта К9 → полка К8 → переборки К1 (2 слоя, 2 шт.) → торцы К2/К3 → борта К4, К5.'),
          ('b', 'Двойные детали (а + б) склеить между собой, отверстия совпадают.'),
          ('b', 'В Т-пазы верхних кромок К1 и торцов вложить гайки M3 до склейки.'),
          ('w', 'Крышку К7 не клеить — она на 6 болтах M3x16.')]),
        ('Скоба плеча ×4', 'С1, С2 — по 2 слоя; планки С4, С5, задняя стенка С6, перемычка С3',
         dict(sh=0, hip=0, knee=0, legs=('FL',), body=False, links=['bracket'], servos=True, electronics=False),
         [('b', 'Склеить С1а+С1б и С2а+С2б. В С2 запрессовать подшипник F625zz заподлицо с гранью, смотрящей к торцу корпуса.'),
          ('b', 'Вставить С4, С5, С6 шипами в С1/С2, сверху С3. Клей ПВА.'),
          ('b', 'В шестигранник С6а вложить гайку M5 (капля клея).'),
          ('b', 'Серво бедра вставить снаружи через окно, ушки — 4 болта M4x16 с гайками.')]),
        ('Бедро и голень ×4', 'Бедро: Б1 + перемычка Б3 клеятся, Б2 на болтах. Голень — коробка Г1, Г2, Г3, Г4 + вкладыши Г5',
         dict(sh=0, hip=0, knee=0, legs=('FL',), body=False, links=['thigh', 'shin'], servos=True, electronics=False,
              explode={'thigh': (0, 0, 0), 'shin': (0, 0, -40)}),
         [('b', 'Б1а+Б1б склеить, запрессовать 2 подшипника (бедро и колено) заподлицо с гранью к серво. Вклеить Б3а+Б3б.'),
          ('b', 'Голень: Г1 (в Г1б — гайка M5), стенки Г3, Г4, наружная Г2 с окном; в низ — 6 вкладышей Г5. Клей.'),
          ('b', 'Стопа: обклеить низ полоской резины (велокамера) или резиновой лентой.'),
          ('b', 'Серво колена — снаружи через окно Г2, 4 болта M4x16.')]),
        ('Лапа на корпус', 'Порядок важен: скоба → серво плеча изнутри → бедро → голень → наружное бедро',
         dict(**stand(), legs=('FL', 'RL'), servos=True, electronics=False),
         [('b', 'Качалку плеча прикрутить к С1 (4 винта M3, отверстия сверлить по качалке Ø2.5 под резьбу или Ø3.4 под гайку).'),
          ('b', 'Скобу вставить сбоку между переборкой К1 и торцом К2, ось M5x25 через торец в подшипник С2, гайка M5 с нейлоном.'),
          ('b', 'Серво плеча — изнутри корпуса в окно К1 до посадки шлица в качалку; 4 болта M4x16 снаружи.'),
          ('b', 'Бедро Б1 — ось M5x16 изнутри через подшипник в гайку С6. Голень — ось M5x16 через подшипник колена в гайку Г1.'),
          ('b', 'Качалки на серво бедра и колена, сверху Б2 — винты M3 в качалки + 2 болта M3x16 в Т-пазы Б3.'),
          ('w', 'Перед установкой качалок выставить серво в 90° (середина хода) — калибровка из программы mike4192.')]),
        ('Электроника', 'Аккумулятор вниз, Pi на полку, PCA9685 и LCD на крышку',
         dict(**stand(), legs=('FL', 'FR', 'RL', 'RR'), servos=True, electronics=True),
         [('b', 'Аккумулятор — в нижний отсек на ремешке-липучке через прорези дна.'),
          ('b', 'UBEC, предохранитель, разветвитель XT60 — под полкой по бокам от аккумулятора (двусторонний скотч).'),
          ('b', 'Raspberry Pi — на полку К8 на стойках M2.5x5. Камера — на торец К2 изнутри, 4 винта M2.'),
          ('b', 'PCA9685 — снизу крышки на стойках M2.5x10, LCD 16x2 — сверху крышки на стойках M3x10.'),
          ('b', 'Выключатель — в окно левого борта К4.'),
          ('b', 'Провода серво ног — через окна в переборках К1.')]),
    ]
    for n, (title, sub, sc, txt) in enumerate(S, 1):
        fig, bg = page(title, sub, num=n)
        img = render(scene(**sc), 38, 24, (1400, 1050))
        img_ax(fig, [0.0, 0.06, 0.62, 0.82], img)
        text(bg, 190, 180, txt, fs=8.2, width=98)
        pdf.savefig(fig); plt.close(fig)
        print('step', n, flush=True)


if __name__ == '__main__':
    os.makedirs(ROOT, exist_ok=True)
    sheets = make_dxf()
    print('листов', len(sheets), [len(s) for s in sheets])
    if '--dxf' not in sys.argv:
        print(make_model_pdf(sheets))
