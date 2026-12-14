"""Print 4 mm walker tracks. Requires reportlab. Pass a destination directory.

A4 portrait, bottom centre to top. Actual size, one page per course, no
borders or registration marks. The paper edition paints only black ink.
Use --labelled for one green simplex PDF with course data and a baseline.
Use --labelled-white for the same sheets with no ink on the background.
"""
import argparse
import csv
from math import cos, radians, sin, tan
from pathlib import Path

from reportlab.lib.pagesizes import A4
from reportlab.lib.units import mm
from reportlab.pdfgen.canvas import Canvas


GREEN = (103, 150, 125)
WIDTH_MM = 4
COURSES = [(kind, side, deg)
           for kind, angles in [('arc', (3, 9, 15)), ('diagonal', (2, 4, 6))]
           for side in (-1, 1) for deg in angles]


def geometry(kind, side, deg):
    angle = radians(deg)
    if kind == 'arc':
        # A circle with vertical tangent at the start and tangent angle
        # 'deg' at the top. Use a cubic with the same endpoint tangents.
        radius = 297 / sin(angle)
        x = side * radius * (1 - cos(angle))
        k = 4 * radius * tan(angle / 4) / 3
        return x, radius, [0, k, x - side*k*sin(angle), 297 - k*cos(angle)]
    return side * 297 * tan(angle), 0, None


def name(course):
    kind, side, deg = course
    return f"{kind}-{'L' if side < 0 else 'R'}-{deg:02d}deg" if deg else 'straight'


def caption(n, course):
    kind, side, deg = course
    direction = '左' if side < 0 else '右'
    title = direction + ('カーブ' if kind == 'arc' else '斜線') if deg else '基準直線'
    return f'{n:02d}   {title}   {deg}°'


def label(c, n, course, green):
    # Keep all ink in the lower left, well clear of the start and centreline.
    _, side, deg = course
    x, radius, _ = geometry(*course)
    direction = ('左 ' if side < 0 else '右 ') if deg else ''
    rows = [('接線角（下端→上端）', f'0° → {deg}°'),
            ('円弧の半径', f'{radius:,.1f} mm')] if radius else [
            ('縦方向からの傾き', f'{direction}{deg}°'), ('始点', '下端中央')]
    rows += [('上端の横ずれ', f'{direction}{abs(x):.1f} mm'),
             ('黒帯の幅', f'{WIDTH_MM} mm')]
    left, right = 12 * mm, 65 * mm
    if green:
        c.setFillColorRGB(.055, .15, .12)
        c.setStrokeColorRGB(.12, .29, .23)
    else:
        c.setFillColorCMYK(0, 0, 0, 1)
        c.setStrokeColorCMYK(0, 0, 0, 1)
    c.setFont('jpB', 13 if green else 12)
    c.drawString(left, 38 * mm, caption(n, course))
    c.setFont('jp', 9)
    c.drawRightString(right, 38 * mm, '進行方向 ↑')
    c.setLineWidth(.5)
    c.line(left, 35.5 * mm, right, 35.5 * mm)
    for i, (key, value) in enumerate(rows):
        y = (30 - 6*i) * mm
        c.setFont('jp', 9.5)
        c.drawString(left, y, key)
        c.setFont('jpB', 10)
        c.drawRightString(right, y, value)


def draw(path, courses, green, labelled=False):
    c = Canvas(str(path), pagesize=A4, pageCompression=1, invariant=1,
               pdfVersion=(1, 7) if labelled else None)
    if labelled:
        c.setTitle('黒帯コース 00–12　実寸 4 mm・A4片面' + ('' if green else '・白地'))
        c.setViewerPreference('Duplex', 'Simplex')
        c.setViewerPreference('PrintScaling', 'None')
    else:
        c.setTitle('Walker / 4 mm / ' + ('Muted green' if green else 'Black ink only'))
    for n, course in enumerate(courses, 0 if labelled else 1):
        key = name(course)
        c.bookmarkPage(key)
        c.addOutlineEntry(caption(n, course) if labelled else f'{n:02d}   {key}', key)
        c.saveState()
        c.translate(A4[0] / 2, 0)
        c.scale(mm, mm)
        if green:
            c.setFillColorRGB(*(value / 255 for value in GREEN))
            c.rect(-105, 0, 210, 297, stroke=0, fill=1)
        c.setStrokeColorCMYK(0, 0, 0, 1)
        c.setLineWidth(WIDTH_MM)
        # Project through the page edges to avoid little triangular gaps.
        c.setLineCap(2)
        end, _, cubic = geometry(*course)
        if cubic:
            c.bezier(0, 0, *cubic, end, 297)
        else:
            c.line(0, 0, end, 297)
        c.restoreState()
        if labelled:
            label(c, n, course, green)
        c.showPage()
    c.save()


def main(root, labelled=False, font_dir=Path('C:/Windows/Fonts'), *, white=False):
    root.mkdir(exist_ok=True, parents=True)
    if labelled or white:
        from reportlab.pdfbase import pdfmetrics
        from reportlab.pdfbase.ttfonts import TTFont
        for key, weight in [('jp', 'Regular'), ('jpB', 'Bold')]:
            pdfmetrics.registerFont(TTFont(key, str(font_dir / f'NotoSansJP-{weight}.ttf')))
        suffix = '-white' if white else ''
        draw(root / f'black-courses-labelled{suffix}-A4.pdf', [('diagonal', 1, 0), *COURSES],
             green=not white, labelled=True)
        return
    for green, edition in [(True, 'green'), (False, 'ink-only')]:
        folder = root / edition
        folder.mkdir(exist_ok=True)
        draw(root / f'courses-{edition}-A4.pdf', COURSES, green)
        draw(folder / '00-straight.pdf', [('diagonal', 1, 0)], green)
        for n, course in enumerate(COURSES, 1):
            draw(folder / f'{n:02d}-{name(course)}.pdf', [course], green)
    with (root/'courses.csv').open('w', newline='', encoding='utf-8-sig') as f:
        rows = csv.writer(f)
        rows.writerow(['page', 'course', 'type', 'direction', 'end_tangent_deg',
                       'start_x_mm', 'end_x_mm', 'radius_mm', 'width_mm'])
        for n, course in enumerate(COURSES, 1):
            kind, side, deg = course
            x, radius, _ = geometry(*course)
            rows.writerow([n, name(course), kind, 'left' if side < 0 else 'right',
                           deg, 105, round(105+x, 3), round(radius, 3) if radius else '', WIDTH_MM])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('destination', type=Path)
    edition = parser.add_mutually_exclusive_group()
    edition.add_argument('--labelled', action='store_true', help='Labelled green simplex PDF')
    edition.add_argument('--labelled-white', action='store_true', help='Labelled simplex PDF, black ink only')
    parser.add_argument('--font-dir', type=Path, default=Path('C:/Windows/Fonts'),
                        help='Directory with NotoSansJP-Regular.ttf and NotoSansJP-Bold.ttf')
    args = parser.parse_args()
    main(args.destination, args.labelled, args.font_dir, white=args.labelled_white)
