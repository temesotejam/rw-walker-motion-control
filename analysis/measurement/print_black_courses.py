"""Print 4 mm walker tracks. Requires reportlab. Pass a destination directory.

A4 portrait, bottom centre to top. Actual size, one page per course, no
borders or registration marks. The paper edition paints only black ink.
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


def draw(path, courses, green):
    c = Canvas(str(path), pagesize=A4, pageCompression=1, invariant=1)
    c.setTitle('Walker / 4 mm / ' + ('Muted green' if green else 'Black ink only'))
    for n, course in enumerate(courses, 1):
        key = name(course)
        c.bookmarkPage(key)
        c.addOutlineEntry(f'{n:02d}   {key}', key)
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
        c.showPage()
    c.save()


def main(root):
    root.mkdir(exist_ok=True, parents=True)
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
    main(parser.parse_args().destination)
