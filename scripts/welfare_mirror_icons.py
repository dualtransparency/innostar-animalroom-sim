"""Small food illustrations drawn with cached Qt paths, with no asset I/O.

These are decorative game illustrations, not food recommendations or rewards.
Coordinates fit a 100-unit square. The renderer supplies its own animation.
"""
from functools import lru_cache
import math

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QPainterPath, QPen


FOOD_KINDS = ('drumstick', 'steak', 'carrot', 'banana')


def _path(start, *segments, close=True):
    path = QPainterPath(QPointF(*start))
    for segment in segments:
        if len(segment) == 2:
            path.lineTo(*segment)
        elif len(segment) == 4:
            path.quadTo(*segment)
        else:
            path.cubicTo(*segment)
    if close:
        path.closeSubpath()
    return path


def _ellipse(x, y, width, height):
    path = QPainterPath()
    path.addEllipse(QRectF(x, y, width, height))
    return path


@lru_cache(maxsize=4)
def _layers(kind):
    """Return immutable-use paths/brushes/pens; construct once per icon kind."""
    layers = []

    def add(path, fill, stroke=None, width=1.):
        pen = (QPen(QColor(stroke), width, Qt.PenStyle.SolidLine,
                    Qt.PenCapStyle.RoundCap, Qt.PenJoinStyle.RoundJoin)
               if stroke else QPen(Qt.PenStyle.NoPen))
        layers.append((path, QColor(fill) if fill else Qt.BrushStyle.NoBrush, pen))

    if kind == 'drumstick':
        # Cream bone with two rounded knuckles; roasted meat overlaps the stem.
        add(_path((37, 56), (47, 65), (28, 80), (29, 88, 21, 91),
                  (13, 92, 9, 85, 12, 79), (5, 76, 8, 67, 15, 65),
                  (21, 63, 25, 67, 25, 69)), '#FFF0D0', '#A77A54', 2.2)
        add(_path((34, 54), (31, 42, 43, 23, 56, 15),
                  (75, 3, 96, 19, 92, 40), (89, 59, 64, 74, 49, 69),
                  (44, 67, 38, 60, 34, 54)), '#CA773C', '#703A25', 3.)
        add(_path((39, 48), (39, 32, 55, 15, 68, 16),
                  (80, 16, 87, 24, 86, 34), (80, 29, 73, 30, 66, 37),
                  (55, 48, 48, 56, 39, 48)), '#E99B51')
        add(_path((49, 31), (55, 23, 63, 20, 68, 22), close=False),
            None, '#FFD9A0', 4.)
        for x, y, radius in ((72, 43, 2.2), (58, 56, 1.9), (78, 32, 1.8)):
            add(_ellipse(x-radius, y-radius, radius*2, radius*2), '#94502C')
    elif kind == 'steak':
        # A thick seared rim and warm pink centre, with cream marbling.
        outline = _path((18, 29), (31, 13, 52, 10, 68, 18),
                        (79, 23, 92, 39, 88, 54), (85, 64, 75, 61, 70, 69),
                        (63, 84, 40, 92, 23, 80), (8, 70, 5, 46, 18, 29))
        add(outline, '#784333', '#EBC394', 3.)
        add(_path((24, 32), (34, 21, 50, 19, 64, 24),
                  (75, 28, 84, 40, 81, 50), (78, 58, 69, 55, 64, 65),
                  (57, 78, 41, 84, 28, 74), (17, 65, 16, 45, 24, 32)),
            '#D9817B', '#F5D9B4', 3.5)
        add(_path((26, 39), (40, 30, 49, 36, 49, 48),
                  (48, 57, 59, 59, 63, 65), close=False), None, '#F7CBAB', 2.5)
        add(_path((36, 76), (33, 64, 39, 57, 48, 54), close=False),
            None, '#F7CBAB', 2.2)
        add(_path((63, 26), (57, 37, 66, 46, 78, 46), close=False),
            None, '#EFB895', 2.)
        for start, end in (((27, 48), (39, 41)), ((53, 70), (68, 60)),
                           ((47, 33), (55, 29))):
            add(_path(start, end, close=False), None, '#AD5B50', 3.)
    elif kind == 'carrot':
        # Golden leaves deliberately avoid the application's excluded green.
        add(_path((57, 31), (49, 19, 50, 7, 56, 5),
                  (63, 8, 64, 18, 62, 28)), '#F2C678', '#A36F33', 2.)
        add(_path((60, 31), (65, 15, 76, 6, 82, 11),
                  (84, 18, 75, 29, 65, 35)), '#E5AE5D', '#A36F33', 2.)
        add(_path((65, 34), (80, 25, 91, 25, 93, 32),
                  (87, 39, 75, 42, 63, 40)), '#FFD995', '#A36F33', 2.)
        add(_path((52, 27), (60, 25, 72, 32, 75, 41),
                  (77, 51, 48, 79, 20, 94), (16, 97, 12, 94, 14, 89),
                  (24, 63, 38, 33, 52, 27)), '#ED8B3B', '#A85029', 2.5)
        add(_path((48, 34), (53, 30, 59, 32, 60, 35),
                  (45, 51, 31, 75, 23, 85), (29, 64, 40, 40, 48, 34)),
            '#FFBA68')
        for start, control in (((40, 48), (44, 49, 49, 53)),
                                ((53, 60), (57, 61, 59, 64)),
                                ((27, 72), (30, 73, 34, 76))):
            add(_path(start, control, close=False), None, '#BF602B', 2.6)
    else:  # banana
        add(_path((19, 20), (28, 56, 65, 58, 83, 13),
                  (92, 38, 76, 69, 58, 82), (35, 100, 9, 87, 11, 63),
                  (10, 45, 15, 29, 19, 20)),
            '#EAB64E', '#AA7836', 2.6)
        # Inner curve distinguishes the crescent without a background cutout.
        add(_path((20, 25), (32, 58, 64, 60, 82, 20),
                  (80, 45, 60, 72, 40, 76), (23, 79, 14, 68, 16, 48),
                  (17, 36, 19, 28, 20, 25)), '#FFE19A')
        add(_path((18, 58), (23, 82, 58, 74, 74, 47), close=False),
            None, '#CD9139', 2.6)
        add(_path((24, 57), (31, 69, 47, 65, 58, 56), close=False),
            None, '#FFF1C5', 3.)
        add(_path((15, 23), (16, 15), (22, 14), (25, 24),
                  (21, 29, 15, 27)), '#8A5837')
        add(_path((79, 15), (83, 10), (88, 11), (87, 17),
                  (83, 21, 79, 15)), '#8A5837')
    return tuple(layers)


def draw_food_icon(painter, kind, center, size, rotation=0., opacity=1.):
    """Paint a crisp vector icon centred at ``center``, preserving painter state.

    ``size`` is the square outer extent in pixels; ``rotation`` is in degrees.
    Unknown icons are ignored. The chicken alias is accepted for drumstick.
    Paths and colour/pen instances are cached, independent of display scale.
    """
    kind = 'drumstick' if kind == 'chicken' else kind
    if kind not in FOOD_KINDS:
        return
    try:
        size, rotation, opacity = float(size), float(rotation), float(opacity)
        if (not all(math.isfinite(value) for value in (size, rotation, opacity))
                or size <= 0. or opacity <= 0.):
            return
    except (TypeError, ValueError):
        return
    painter.save()
    try:
        painter.setOpacity(painter.opacity()*min(1., opacity))
        painter.translate(center)
        painter.rotate(rotation)
        painter.scale(size/100., size/100.)
        painter.translate(-50., -50.)
        for path, brush, pen in _layers(kind):
            painter.setPen(pen)
            painter.setBrush(brush)
            painter.drawPath(path)
    finally:
        painter.restore()
