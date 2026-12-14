"""PDF «что нужно» для фанерной версии: python pw_list.py -> ../../plywood/1_chto_nuzhno.pdf"""
import os
from reportlab.lib import colors
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import Paragraph, SimpleDocTemplate, Spacer, Table, TableStyle, KeepTogether
import pw_geom as G

pdfmetrics.registerFont(TTFont('DV', '/usr/share/fonts/dejavu-sans-fonts/DejaVuSans.ttf'))
pdfmetrics.registerFont(TTFont('DVB', '/usr/share/fonts/dejavu-sans-fonts/DejaVuSans-Bold.ttf'))
OUT = os.path.abspath(os.path.join(os.path.dirname(__file__), '../../plywood/1_chto_nuzhno.pdf'))

area = sum(p.poly.area * p.qty for p in G.build()) / 1e6
SERVOS, JOINTS = 12, 12

SECTIONS = [
    ('1. Материал', [
        ('Фанера берёзовая ФК 4 мм, сорт 2/2 или 2/3', '1 лист 1525×1525',
         f'Деталей {area:.2f} м², на столе 600×400 — 4 заготовки. Запас на ошибки. Не тополь и не строительная. ≈ 900–1500 сом'),
    ]),
    ('2. Механика (вместо напечатанных деталей)', [
        ('Подшипник F625zz (5×16×5, с буртиком)', '12', 'По одному на сустав, напротив вала серво'),
        ('Качалка серво металлическая круглая 25T, Ø25 мм', '12', 'С резьбой M3 в отверстиях. Пластиковые из комплекта не годятся'),
        ('Резина на стопы (полоса велокамеры ~40×100 мм)', '4', 'Клеить на низ голени'),
        ('Ремешок-липучка 20 мм, 30 см', '1', 'Аккумулятор'),
    ]),
    ('3. Крепёж', [
        ('Болт M4×16 (DIN 912) + гайка M4 + шайба M4', '48 + 48 + 48', 'Ушки серво: 12 серво × 4'),
        ('Винт M3×10', '48', 'Качалки к фанере: 12 × 4. Если в качалке нет резьбы — M3×12 + 48 гаек'),
        ('Болт M3×16 + гайка M3', '14 + 14', 'Т-пазы: наружные пластины бедра (8), крышка (6)'),
        ('Болт M5×16 (DIN 912) + гайка M5', '8 + 8', 'Оси бедра и колена (гайка в шестигранном гнезде)'),
        ('Болт M5×25 + гайка M5 с нейлоновым кольцом', '4 + 4', 'Оси плеча, через торец корпуса'),
        ('Шайба M5 (DIN 125)', '36', '3 на сустав'),
        ('Стойка M2.5×5 + винты', '4', 'Raspberry Pi'),
        ('Стойка M2.5×10 + винты', '4', 'PCA9685 под крышкой'),
        ('Стойка M3×10 + винты', '4', 'LCD 16×2 на крышке'),
        ('Винт M2×8 + гайка + шайба-проставка', '4', 'Камера'),
    ]),
    ('4. Расходники', [
        ('Клей ПВА столярный Д3', '1 флакон', 'Все шипы и двойные пластины'),
        ('Эпоксидка или суперклей', '1', 'Если подшипник сидит свободно'),
        ('Лак или пропитка для дерева', '1', 'Фанера не впитает влагу и не разбухнет'),
        ('Наждачка 120–180', '1', 'Зачистить мостики после фрезера'),
    ]),
    ('5. Электроника', [
        ('Всё по docs/parts_list_final.pdf', '—', 'Без изменений. Крепёж из раздела 6 того списка не нужен — он для печатных деталей'),
    ]),
]

STEPS = [
    'Купить фанеру и замерить толщину штангенциркулем в 5 местах. Если не 4.0 мм — поменять T в tools/plywood/pw_geom.py '
    'и запустить pw_out.py: пазы и все размеры пересчитаются.',
    'Сначала вырезать пробную деталь dxf/0_TEST.dxf. Подобрать: паз — шип входит туго от руки; подшипник — входит с усилием; '
    'гайка M5 — не проворачивается. Если не так — сказать мне, поправлю зазоры.',
    'Резать листы dxf/list_1…4: сначала слой CUT_INNER (отверстия), потом CUT_OUTER (контур). Слои LABELS_NO_CUT и SHEET_NO_CUT не резать.',
    'Фреза 3.175 мм (1/8"), спиральная; 2–3 прохода по 1.5–2 мм; 2–3 мостика на деталь. Режимы подобрать на пробной детали.',
    'Подписать детали карандашом по PDF 2 (коды на листах), зачистить мостики.',
    'Собрать по PDF 2: корпус → скобы плеч → бедра и голени → лапы на корпус → электроника.',
    'Калибровка серво и запуск — программа mike4192, как для обычной SpotMicro.',
]

LIMITS = [
    'Длина корпуса 241 мм, ширина по лапам 283 мм (на 5 см шире печатной), высота в стойке ≈ 240 мм.',
    'Фанера ≈ 1.05 кг, собака целиком ≈ 2.3 кг — тяжелее печатной; ходьба — да, бег и прыжки — нет.',
    'Плечо внутрь — только до 20° (в программе стоит 31°): дальше бедро упрётся в корпус. Наружу — до 31°.',
    'Проверено в 3D: в стойке, при ходьбе и приседе детали и серво друг в друга не входят (336 поз на лапу).',
]

FILES = [
    ('2_raskroy_model_sborka.pdf', 'модель, сборка по шагам, все детали с размерами, раскладка на столе'),
    ('dxf/0_TEST.dxf', 'пробная деталь — резать первой'),
    ('dxf/list_*_600x400.dxf', 'листы для станка (стол 600×400 мм)'),
    ('dxf/detali/*.dxf', 'каждая деталь отдельно — если раскладывать в своей программе'),
    ('tools/plywood/', 'генератор: pw_geom.py — геометрия, pw_check.py — проверка в 3D, pw_out.py — DXF и PDF'),
]


def main():
    st = lambda n, **k: ParagraphStyle(n, fontName=k.pop('f', 'DV'), **k)
    H1, H2 = st('h1', f='DVB', fontSize=17, leading=21), st('h2', f='DVB', fontSize=11.5, leading=15, spaceBefore=8, spaceAfter=3)
    P, C, CB = st('p', fontSize=9, leading=12), st('c', fontSize=8.2, leading=10.4), st('cb', f='DVB', fontSize=8.2, leading=10.4)
    doc = SimpleDocTemplate(OUT, pagesize=A4, leftMargin=14 * mm, rightMargin=14 * mm, topMargin=12 * mm, bottomMargin=12 * mm,
                            title='SpotMicro из фанеры — что нужно')
    s = [Paragraph('SpotMicro из фанеры 4 мм — что нужно', H1),
         Paragraph('Фрезер, фанера 4 мм, те же серво и электроника. Кинематика как у оригинала — программа mike4192 подходит без изменений.', P),
         Spacer(1, 4)]
    for title, rows in SECTIONS:
        data = [[Paragraph(a, CB), Paragraph(b, C), Paragraph(c, C)] for a, b, c in rows]
        t = Table(data, colWidths=[68 * mm, 26 * mm, 88 * mm])
        t.setStyle(TableStyle([('VALIGN', (0, 0), (-1, -1), 'TOP'), ('LINEBELOW', (0, 0), (-1, -1), 0.3, colors.HexColor('#dddddd')),
                               ('TOPPADDING', (0, 0), (-1, -1), 2.5), ('BOTTOMPADDING', (0, 0), (-1, -1), 2.5)]))
        s += [KeepTogether([Paragraph(title, H2), t])]
    s += [Paragraph('6. Инструмент', H2),
          Paragraph('Фрезер, фреза 3.175 мм; штангенциркуль; шестигранники 2, 2.5, 3, 4; сверло 2.5 мм (под резьбу M3 в качалке) или 3.4 мм; '
                    'струбцины или грузы на время склейки.', P)]
    s += [Paragraph('7. Порядок', H2)] + [Paragraph(f'{i}. {t}', P) for i, t in enumerate(STEPS, 1)]
    s += [Paragraph('8. Что получится', H2)] + [Paragraph('• ' + t, P) for t in LIMITS]
    s += [Paragraph('9. Файлы (папка plywood/)', H2)]
    t = Table([[Paragraph(a, CB), Paragraph(b, C)] for a, b in FILES], colWidths=[62 * mm, 120 * mm])
    t.setStyle(TableStyle([('VALIGN', (0, 0), (-1, -1), 'TOP'), ('TOPPADDING', (0, 0), (-1, -1), 2), ('BOTTOMPADDING', (0, 0), (-1, -1), 2)]))
    s.append(t)
    doc.build(s)
    print(OUT)


if __name__ == '__main__':
    main()
