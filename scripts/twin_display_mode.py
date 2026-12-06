#!/usr/bin/env python3
"""Touch-friendly observation page. Consumes validated display data and QImages.

There are no timers, device handles or control clients in this module.
Illustrations and fonts are bundled presentation assets.
The host owns freshness, image decoding, rendering and fullscreen transitions.
"""
import math
import time

from PySide6.QtCore import QPointF, QRectF, Qt, Signal, QSize
from PySide6.QtGui import QColor, QFont, QPainter, QPainterPath, QPen, QPixmap, QPolygonF
from PySide6.QtSvg import QSvgRenderer
from PySide6.QtWidgets import (QFrame, QGridLayout, QHBoxLayout, QLabel,
                              QPushButton, QSizePolicy, QStackedWidget, QVBoxLayout, QWidget)

from dengo_theme import ASSET_DIR, COLORS, brand_pixmap, icon


INK = COLORS.get('ink', '#28231F')
MUTED = COLORS.get('muted', '#796C60')
FAINT = '#A39585'
HEALTHY = COLORS.get('healthy', '#3E628C')
BLUE = COLORS.get('red', '#CA0000')
AMBER = '#987329'
LINE = COLORS.get('line', '#DDCFB9')
CREAM = COLORS.get('cream', '#FEF7E9')
SURFACE = COLORS.get('surface', '#FFFEF4')


def _finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _number(value, digits=2, suffix=''):
    return f'{value:.{digits}f}{suffix}' if _finite(value) else '—'


def _label(text='', name='displayText'):
    item = QLabel(text)
    item.setObjectName(name)
    item.setTextFormat(Qt.TextFormat.PlainText)
    return item


def _font(size, bold=False):
    font = QFont('Work Sans')
    font.setPixelSize(size)
    font.setBold(bold)
    return font


def _text(painter, rect, text, color=MUTED, size=12, align=Qt.AlignmentFlag.AlignCenter, bold=False):
    painter.setPen(QColor(color))
    painter.setFont(_font(size, bold))
    painter.drawText(QRectF(rect), align, str(text))


class _Image(QWidget):
    """Aspect-correct image with an explicit empty state; never caches stale frames."""
    def __init__(self, placeholder, background='#EEE5D6', parent=None, *, cover=False):
        super().__init__(parent)
        self.image = None
        self.placeholder = placeholder
        self.background = background
        self.cover = cover
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.setMinimumSize(1, 1)

    def set_image(self, image):
        self.image = image if image is not None and not image.isNull() else None
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform)
        p.fillRect(self.rect(), QColor(self.background))
        if self.image is not None:
            mode = Qt.AspectRatioMode.KeepAspectRatioByExpanding if self.cover else Qt.AspectRatioMode.KeepAspectRatio
            target = self.image.size().scaled(self.size(), mode)
            rect = QRectF((self.width()-target.width())/2, (self.height()-target.height())/2,
                          target.width(), target.height())
            p.drawImage(rect, self.image)
        else:
            _text(p, self.rect(), self.placeholder, FAINT, 13)
        p.end()


class _Card(QFrame):
    def __init__(self, eyebrow, title, icon_name=None):
        super().__init__()
        self.setObjectName('displayCard')
        self.layout = QVBoxLayout(self)
        self.layout.setContentsMargins(20, 18, 20, 16)
        self.layout.setSpacing(8)
        head = QHBoxLayout()
        titles = QVBoxLayout()
        titles.setSpacing(3)
        self.eyebrow = _label(eyebrow, 'displayEyebrow')
        self.title = _label(title, 'displayTitle')
        titles.addWidget(self.eyebrow)
        titles.addWidget(self.title)
        head.addLayout(titles)
        head.addStretch()
        if icon_name:
            symbol = QLabel()
            symbol.setPixmap(icon(icon_name, 26, INK).pixmap(26, 26))
            symbol.setFixedSize(30, 32)
            head.addWidget(symbol, 0, Qt.AlignmentFlag.AlignTop)
        self.badge = _label('Waiting', 'displayBadge')
        self.layout.addLayout(head)
        self.layout.addWidget(self.badge, 0, Qt.AlignmentFlag.AlignLeft)
        self.note = _label('', 'displayNote')
        self.note.setWordWrap(True)

    def set_badge(self, text, valid=False):
        self.badge.setText(text)
        self.badge.setStyleSheet('color: '+(HEALTHY if valid else AMBER)+';')


class DepthLegend(QWidget):
    """Metric depth range; the producer's image palette is left unchanged."""
    def __init__(self, parent=None):
        super().__init__(parent)
        self.range_m = [.3, 8.]
        self.setFixedHeight(28)

    def paintEvent(self, event):
        p = QPainter(self)
        p.setPen(QPen(QColor('#8A99AC'), 1))
        p.drawLine(QPointF(0, 3), QPointF(self.width(), 3))
        for fraction in (0., .25, .5, .75, 1.):
            x = fraction * max(0, self.width()-1)
            p.drawLine(QPointF(x, 0), QPointF(x, 6))
        _text(p, QRectF(0, 7, self.width()/2, 19), 'NEAR '+_number(self.range_m[0], 1, ' m'),
              MUTED, 10, Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter)
        _text(p, QRectF(self.width()/2, 7, self.width()/2, 19), 'FAR '+_number(self.range_m[1], 1, ' m'),
              MUTED, 10, Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        p.end()


class _Trail(QWidget):
    def __init__(self):
        super().__init__()
        self.data = {}
        self.setMinimumHeight(80)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.fillRect(self.rect(), QColor('#F5EDDE'))
        rect = QRectF(self.rect()).adjusted(15, 14, -15, -20)
        segments = self.data.get('segments') or []
        points = [point for seg in segments for point in seg.get('points', [])
                  if _finite(point.get('x_m')) and _finite(point.get('y_m'))]
        current = self.data.get('current') if self.data.get('valid') else None
        if isinstance(current, dict) and _finite(current.get('x_m')) and _finite(current.get('y_m')):
            points = points+[current]
        else:
            current = None
        xs = [v['x_m'] for v in points] or [0.]
        ys = [v['y_m'] for v in points] or [0.]
        cx, cy = (min(xs)+max(xs))/2, (min(ys)+max(ys))/2
        scale = min(rect.width()/max(1., (max(xs)-min(xs))*1.25),
                    rect.height()/max(1., (max(ys)-min(ys))*1.25))
        def pos(x, y):
            return QPointF(rect.center().x()+(x-cx)*scale, rect.center().y()-(y-cy)*scale)
        # Pixel grid stays bounded even after an odometry origin change.
        p.setPen(QPen(QColor('#E5D8C3'), 1))
        for i in range(1, 8):
            x = rect.left()+i*rect.width()/8
            p.drawLine(QPointF(x, rect.top()), QPointF(x, rect.bottom()))
        for i in range(1, 5):
            y = rect.top()+i*rect.height()/5
            p.drawLine(QPointF(rect.left(), y), QPointF(rect.right(), y))
        for seg in segments:
            path = QPainterPath()
            started = False
            for point in seg.get('points', []):
                if not _finite(point.get('x_m')) or not _finite(point.get('y_m')):
                    started = False
                    continue
                xy = pos(point['x_m'], point['y_m'])
                path.lineTo(xy) if started else path.moveTo(xy)
                started = True
            p.setPen(QPen(QColor(BLUE if self.data.get('valid') else FAINT), 2.5))
            p.drawPath(path)
        if current is not None:
            xy = pos(current['x_m'], current['y_m'])
            yaw = current.get('yaw_rad') if _finite(current.get('yaw_rad')) else 0.
            p.save()
            p.translate(xy)
            p.rotate(-math.degrees(yaw))
            p.setPen(QPen(QColor(SURFACE), 1.2))
            p.setBrush(QColor(BLUE))
            p.drawPolygon(QPolygonF([QPointF(11, 0), QPointF(-8, -7), QPointF(-4, 0), QPointF(-8, 7)]))
            p.restore()
        else:
            _text(p, rect, 'Waiting for valid odometry', FAINT, 13)
        p.setPen(QPen(QColor(MUTED), 2))
        bar = min(60., max(20., rect.width()/4))
        p.drawLine(QPointF(rect.left(), self.height()-10), QPointF(rect.left()+bar, self.height()-10))
        _text(p, QRectF(rect.left()+bar+7, self.height()-21, 90, 20), _number(bar/max(scale, 1e-9), 2, ' m'), FAINT, 10,
              Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter)
        _text(p, QRectF(self.width()-85, self.height()-22, 75, 20), 'X →  Y ↑', FAINT, 10)
        p.end()


class _Chassis(QWidget):
    """Body-relative distance rays and measured steering angles, not an obstacle map."""
    def __init__(self):
        super().__init__()
        self.chassis = {}
        self.distance = {}
        self.setMinimumHeight(96)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        cx, cy = self.width()/2, self.height()/2
        extent = min(self.width()*.22, self.height()*.31)
        bw, bh = extent*1.12, min(extent*1.18, max(25., self.height()-70.))
        body = QRectF(cx-bw/2, cy-bh/2, bw, bh)
        p.setPen(QPen(QColor(LINE), 1.2))
        p.setBrush(QColor('#EADFCB'))
        p.drawRoundedRect(body, 12, 12)
        _text(p, QRectF(cx-15, cy-14, 30, 28), '↑', MUTED, 24)
        channels = {v.get('name'): v for v in self.distance.get('channels', [])}
        for name, label, dx, dy in [('front', 'FRONT', 0, -1), ('right', 'RIGHT', 1, 0),
                                    ('rear', 'REAR', 0, 1), ('left', 'LEFT', -1, 0)]:
            item = channels.get(name, {})
            valid = item.get('valid') is True and _finite(item.get('distance_m'))
            value = item.get('distance_m') if valid else None
            color = HEALTHY if valid else FAINT
            if valid and value < .3:
                color = AMBER
            start = QPointF(cx+dx*(bw/2+9), cy+dy*(bh/2+9))
            end = QPointF(cx+dx*(bw/2+24), cy+dy*(bh/2+24))
            p.setPen(QPen(QColor(color), 2, Qt.PenStyle.SolidLine if valid else Qt.PenStyle.DotLine))
            p.drawLine(start, end)
            if dx:
                text_rect = QRectF(cx+dx*(bw/2+47)-39, cy-21, 78, 42)
                text = label+'\n'+(_number(value, 2, ' m') if valid else 'No data')
            else:
                text_rect = QRectF(cx-62, 0 if dy < 0 else self.height()-20, 124, 20)
                text = label+'  '+(_number(value, 2, ' m') if valid else 'No data')
            _text(p, text_rect, text, color, 11)
        positions = {'front_left':(-1,-1), 'front_right':(1,-1), 'rear_left':(-1,1), 'rear_right':(1,1)}
        wheels = {v.get('name'):v for v in self.chassis.get('wheels', [])}
        for name, (dx, dy) in positions.items():
            item = wheels.get(name, {})
            valid = item.get('valid') is True and _finite(item.get('steering_rad'))
            color = HEALTHY if valid else FAINT
            if valid and abs(item.get('rpm') or 0) > .5:
                color = BLUE
            p.save()
            p.translate(cx+dx*bw*.50, cy+dy*bh*.34)
            p.rotate(-math.degrees(item['steering_rad']) if valid else 0)
            p.setPen(QPen(QColor(color), 2))
            p.setBrush(QColor(SURFACE))
            p.drawRoundedRect(QRectF(-5, -12, 10, 24), 3, 3)
            if valid:
                p.drawLine(QPointF(0, -7), QPointF(0, 5))
            else:
                p.drawLine(QPointF(-3, -4), QPointF(3, 4))
                p.drawLine(QPointF(-3, 4), QPointF(3, -4))
            p.restore()
        p.end()


class _Imu(QWidget):
    def __init__(self):
        super().__init__()
        self.data = {}
        self.setMinimumHeight(66)
        self.setMaximumHeight(84)

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        radius = min(28., self.height()/2-7)
        center = QPointF(radius+6, self.height()/2)
        p.setPen(QPen(QColor(LINE), 2))
        p.drawEllipse(center, radius, radius)
        valid = self.data.get('yaw_valid') is True and _finite(self.data.get('yaw_rad'))
        if valid:
            yaw = self.data['yaw_rad']
            p.setPen(QPen(QColor(BLUE), 2.5))
            p.drawLine(center, QPointF(center.x()-math.sin(yaw)*radius*.77,
                                       center.y()-math.cos(yaw)*radius*.77))
            p.setBrush(QColor(BLUE))
            p.drawEllipse(center, 3, 3)
        else:
            _text(p, QRectF(center.x()-radius, center.y()-radius, radius*2, radius*2), '—', FAINT, 19)
        x = radius*2+22
        _text(p, QRectF(x, 1, self.width()-x, 22), 'IMU / RELATIVE HEADING', MUTED, 11,
              Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter)
        value = _number(math.degrees(self.data['yaw_rad']), 1, '°') if valid else 'Not ready'
        _text(p, QRectF(x, 21, self.width()-x, 27), value, BLUE if valid else FAINT, 21,
              Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter, True)
        rate = self.data.get('wz_rad_s') if self.data.get('valid') else None
        speed = _number(math.degrees(rate), 1, '°/s') if _finite(rate) else '—'
        _text(p, QRectF(x, 48, self.width()-x, 18), 'Rate '+speed+' · mount calibration pending', FAINT, 10,
              Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter)
        p.end()


class _TaskProgress(QWidget):
    def __init__(self):
        super().__init__()
        self.progress = None
        self.setFixedHeight(8)

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QColor('#E7D9C3'))
        p.drawRoundedRect(QRectF(self.rect()), 4, 4)
        if _finite(self.progress):
            p.setBrush(QColor(BLUE))
            p.drawRoundedRect(QRectF(0, 0, self.width()*min(1., max(0., self.progress)), self.height()), 4, 4)
        p.end()


class _Botanical(QWidget):
    """Quiet brand illustration, visually separate from task feedback."""
    def __init__(self):
        super().__init__()
        self.setFixedHeight(60)
        self.art = QSvgRenderer(str(ASSET_DIR / 'botanical-line.svg'))

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        _text(p, QRectF(0, 10, max(100, self.width()-120), 38), 'CURRENT TASK\nEXECUTION STATUS',
              MUTED, 10, Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter)
        self.art.render(p, QRectF(self.width()-112, 0, 108, 60))
        p.end()


class RobotDisplay(QWidget):
    """Live or simulated presentation with a host-owned stop-current-plan action.

    The explicit source setters never translate simulation into measured data.
    All events emitted here require a user click; updating the view emits none.
    """
    exit_requested = Signal()
    stop_requested = Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName('robotDisplay')
        self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        self.setStyleSheet("""
            QWidget#robotDisplay { background: #080A0D; }
            QLabel { background: transparent; font-family: 'Work Sans'; color: #28231F; }
            QFrame#displayCard { background: #FFFEF4; border: 1px solid #DDCFB9; border-radius: 8px; }
            QFrame#displayStage { background: #080A0D; border: 1px solid #343A44; border-radius: 8px; }
            QFrame#displayTaskCard { background: #FFF9EE; border: 1px solid #D7C2A4; border-top: 4px solid #CA0000; border-radius: 8px; }
            QFrame#displayHeader { background: #FEF7E9; border-bottom: 1px solid #DDCFB9; border-radius: 8px; }
            QLabel#displayEyebrow { color: #CA0000; font-size: 10px; font-weight: 600; letter-spacing: 2px; }
            QLabel#displayTitle { color: #28231F; font-size: 20px; font-weight: 500; }
            QLabel#displayBadge { font-size: 10px; background: #F1E7D5; padding: 4px 8px; border-radius: 3px; }
            QLabel#displayNote { color: #796C60; font-size: 10px; }
            QLabel#displayBrand { color: #28231F; font-size: 20px; font-weight: 500; letter-spacing: 1px; }
            QLabel#displaySubtitle { color: #796C60; font-size: 10px; letter-spacing: 1px; }
            QLabel#displayValue { color: #28231F; font-size: 32px; font-weight: 500; }
            QLabel#displayStageTitle { color: #F5F2E9; font-size: 30px; font-weight: 500; letter-spacing: -1px; padding: 0 14px; }
            QLabel#displayTaskTitle { color: #28231F; font-size: 28px; font-weight: 500; }
            QLabel#displayTaskStatus { color: #3E628C; font-size: 13px; }
            QLabel#displayCenterNote { color: #B0B6C0; font-size: 10px; padding: 0 14px; }
            QFrame#displayStage QLabel#displayEyebrow { color: #D8CABB; padding-left: 14px; }
            QFrame#displayStage QLabel#displayBadge { background: #171A20; color: #B0B6C0; }
            QFrame#displayHeader QLabel#displaySubtitle { color: #796C60; }
            QLabel#displayStreamTitle { color: #28231F; font-size: 11px; font-weight: 600; letter-spacing: 1px; }
            QLabel#displayStreamStatus { color: #3E628C; font-size: 10px; }
            QPushButton#displayExit { color: #28231F; background: #FFFEF4; border: 1px solid #28231F; border-radius: 4px; padding: 8px 18px; font-family: 'Work Sans'; font-size: 13px; font-weight: 500; }
            QPushButton#displayExit:hover { background: #EFE1CC; }
            QPushButton#displayExit:pressed { background: #E5D5BA; }
            QPushButton#displayStop { background: #CA0000; color: #FFFEF4; border: 1px solid #CA0000; border-radius: 4px; font-family: 'Work Sans'; font-size: 14px; font-weight: 600; padding: 8px 18px; }
            QPushButton#displayStop:hover { background: #AC0000; }
            QPushButton#displayStop:disabled { background: #E9D8C3; color: #9C8875; border-color: #DDCFB9; }
            QPushButton#displayMapTool { background: #171A20; color: #F5F2E9;
                border: 1px solid #343A44; border-radius: 4px; padding: 4px 8px; }
            QPushButton#displayMapTool:hover { background: #343A44; }
        """)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(18, 12, 18, 12)
        layout.setSpacing(13)
        header_frame = QFrame()
        header_frame.setObjectName('displayHeader')
        header = QHBoxLayout(header_frame)
        header.setContentsMargins(20, 8, 16, 10)
        header.setSpacing(22)
        brand = QLabel()
        brand.setPixmap(brand_pixmap(132, 'ink'))
        brand.setFixedWidth(142)
        header.addWidget(brand)
        masthead = QVBoxLayout()
        masthead.setSpacing(3)
        self.masthead_title = _label('Innostar Animal Care', 'displayBrand')
        self.masthead_subtitle = _label('DENGO  /  LIVE ROBOT OBSERVATORY', 'displaySubtitle')
        masthead.addWidget(self.masthead_title)
        masthead.addWidget(self.masthead_subtitle)
        header.addLayout(masthead)
        header.addStretch()
        self.health = _label('Waiting for robot data', 'displayBadge')
        header.addWidget(self.health)
        self.exit_button = QPushButton('Open Studio')
        self.exit_button.setObjectName('displayExit')
        self.exit_button.setIcon(icon('expand', 18, INK))
        self.exit_button.setIconSize(QSize(18, 18))
        self.exit_button.setMinimumHeight(48)
        self.exit_button.clicked.connect(self.exit_requested)
        self.stop_button = QPushButton('Stop task')
        self.stop_button.setObjectName('displayStop')
        self.stop_button.setIcon(icon('stop', 18, SURFACE))
        self.stop_button.setIconSize(QSize(18, 18))
        self.stop_button.setMinimumSize(148, 48)
        self.stop_button.setEnabled(False)
        self.stop_button.clicked.connect(self.stop_requested)
        header.addWidget(self.stop_button)
        header.addWidget(self.exit_button)
        layout.addWidget(header_frame)
        self.stop_status = _label('', 'displayNote')
        self.stop_status.setStyleSheet('color: #B0B6C0;')
        self.stop_status.setWordWrap(True)
        layout.addWidget(self.stop_status)
        grid = QGridLayout()
        grid.setHorizontalSpacing(18)
        grid.setVerticalSpacing(18)
        grid.setColumnStretch(0, 27)
        grid.setColumnStretch(1, 46)
        grid.setColumnStretch(2, 27)
        grid.setRowStretch(0, 3)
        grid.setRowStretch(1, 2)
        layout.addLayout(grid, 1)

        self.camera = _Card('01 / PERCEPTION', 'Camera streams', 'camera')
        self.last_display_state, self.last_display_images = {}, {}
        self.rgb_views = QWidget()
        rgb_layout = QVBoxLayout(self.rgb_views)
        rgb_layout.setContentsMargins(0, 0, 0, 0)
        rgb_layout.setSpacing(5)
        eye_row = QHBoxLayout()
        eye_row.setSpacing(8)
        self.camera_images = {}
        for eye, title in [('left', 'LEFT RGB'), ('depth', 'DEPTH')]:
            eye_layout = QVBoxLayout()
            eye_layout.setSpacing(3)
            stream_header = QHBoxLayout()
            stream_header.addWidget(_label(title, 'displayStreamTitle'))
            stream_header.addStretch()
            status = _label('Unavailable', 'displayStreamStatus')
            stream_header.addWidget(status)
            eye_layout.addLayout(stream_header)
            image = _Image('Waiting for RGB image' if eye == 'left' else 'Waiting for valid depth')
            eye_layout.addWidget(image, 1)
            if eye == 'left':
                self.camera_images[eye] = image
                self.rgb_status = status
                self.rgb_note = _label('Left RGB · unrectified', 'displayNote')
                self.rgb_note.setWordWrap(True)
                self.rgb_note.setMinimumHeight(28)
                eye_layout.addWidget(self.rgb_note)
            else:
                self.depth_image = image
                self.depth_status = status
                self.depth_scale = DepthLegend()
                eye_layout.addWidget(self.depth_scale)
            eye_row.addLayout(eye_layout, 1)
        rgb_layout.addLayout(eye_row, 1)
        self.depth_note = _label('Depth unavailable · waiting for fresh data', 'displayNote')
        self.depth_note.setWordWrap(True)
        rgb_layout.addWidget(self.depth_note)
        self.camera.layout.addWidget(self.rgb_views, 2)
        divider = QFrame()
        divider.setFrameShape(QFrame.Shape.HLine)
        divider.setStyleSheet('color: #DDCFB9;')
        self.camera.layout.addWidget(divider)
        self.thermal_view = QWidget()
        thermal_layout = QVBoxLayout(self.thermal_view)
        thermal_layout.setContentsMargins(0, 0, 0, 0)
        thermal_layout.setSpacing(5)
        thermal_header = QHBoxLayout()
        thermal_header.addWidget(_label('THERMAL  /  TINY-1C', 'displayStreamTitle'))
        thermal_header.addStretch()
        self.thermal_status = _label('No thermal', 'displayStreamStatus')
        thermal_header.addWidget(self.thermal_status)
        thermal_layout.addLayout(thermal_header)
        self.thermal_image = _Image('Waiting for thermal image')
        thermal_layout.addWidget(self.thermal_image, 1)
        self.thermal_metrics = _label('MIN —  /  MAX —\nCENTER —', 'displayTaskStatus')
        self.thermal_metrics.setWordWrap(True)
        thermal_layout.addWidget(self.thermal_metrics)
        self.thermal_note = _label('Waiting for fresh thermal data', 'displayNote')
        self.thermal_note.setWordWrap(True)
        thermal_layout.addWidget(self.thermal_note)
        self.camera.layout.addWidget(self.thermal_view, 3)
        grid.addWidget(self.camera, 0, 0)

        self.center = QFrame()
        self.center.setObjectName('displayStage')
        center = QVBoxLayout(self.center)
        center.setContentsMargins(0, 14, 0, 12)
        center.setSpacing(9)
        line = QHBoxLayout()
        self.stage_eyebrow = _label('ROBOT / LIVE TELEMETRY', 'displayEyebrow')
        line.addWidget(self.stage_eyebrow)
        line.addStretch()
        self.stage_badge = _label('●  LIVE MIRROR', 'displayBadge')
        self.stage_badge.setStyleSheet('color: #86ADDF;')
        line.addWidget(self.stage_badge)
        center.addLayout(line)
        self.stage_title = _label('Robot state', 'displayStageTitle')
        center.addWidget(self.stage_title)
        self.robot_image = _Image('Waiting for live robot pose', '#080A0D', cover=True)
        center.addWidget(self.robot_image, 1)
        self.robot_status = _label('Waiting for joint feedback', 'displayTaskStatus')
        self.robot_status.setAlignment(Qt.AlignmentFlag.AlignCenter)
        center.addWidget(self.robot_status)
        self.robot_note = _label('Live feedback · joint mapping calibration pending', 'displayCenterNote')
        self.robot_note.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.robot_note.setWordWrap(True)
        center.addWidget(self.robot_note)
        grid.addWidget(self.center, 0, 1, 2, 1)

        self.odometry = _Card('02 / ODOMETRY & ROUTE', 'Movement & traces', 'route')
        self.trail = _Trail()
        self.map_stack = QStackedWidget()
        self.map_stack.addWidget(self.trail)
        self.facility_map = None
        self._facility_scene = None
        self.map_tools = QWidget()
        map_tools = QHBoxLayout(self.map_tools)
        map_tools.setContentsMargins(0, 0, 0, 0)
        map_tools.setSpacing(4)
        for title, method, argument in [('−', 'zoom_by', .8), ('+', 'zoom_by', 1.25),
                                        ('Route', 'fit_route', None), ('Robot', 'focus_current', None)]:
            button = QPushButton(title)
            button.setObjectName('displayMapTool')
            button.setMinimumHeight(28)
            button.clicked.connect(lambda checked=False, m=method, a=argument: self._map_action(m, a))
            map_tools.addWidget(button)
        self.map_tools.hide()
        self.odometry.layout.addWidget(self.map_tools)
        self.odometry.layout.addWidget(self.map_stack, 1)
        metrics = QHBoxLayout()
        self.path_value, self.speed_value = _label('—', 'displayValue'), _label('—', 'displayValue')
        for title, value in [('DISTANCE / m', self.path_value), ('SPEED / m·s⁻¹', self.speed_value)]:
            cell = QVBoxLayout()
            cell.setSpacing(1)
            cell.addWidget(_label(title, 'displayNote'))
            cell.addWidget(value)
            metrics.addLayout(cell, 1)
        self.odometry.layout.addLayout(metrics)
        self.heading = _label('HEADING —', 'displayNote')
        self.odometry.layout.addWidget(self.heading)
        self.odometry.layout.addWidget(self.odometry.note)
        grid.addWidget(self.odometry, 0, 2)

        self.sensors = _Card('03 / SENSORS', 'Body & surroundings', 'radar')
        self.chassis_plot = _Chassis()
        self.sensors.layout.addWidget(self.chassis_plot, 1)
        self.wheel_legend = _label('4-wheel steering  ·  blue stationary / red moving', 'displayNote')
        self.sensors.layout.addWidget(self.wheel_legend)
        self.imu = _Imu()
        self.sensors.layout.addWidget(self.imu)
        self.sensors.layout.addWidget(self.sensors.note)
        grid.addWidget(self.sensors, 1, 0)

        self.task = _Card('04 / TASK', 'Task status', 'spark')
        self.task.setObjectName('displayTaskCard')
        self.task_title = _label('Waiting for status', 'displayTaskTitle')
        self.task_title.setWordWrap(True)
        self.task.layout.addWidget(_Botanical())
        self.task.layout.addWidget(self.task_title)
        self.task_status = _label('No motion in progress', 'displayTaskStatus')
        self.task_status.setWordWrap(True)
        self.task.layout.addWidget(self.task_status)
        self.task.layout.addSpacing(12)
        self.task_progress = _TaskProgress()
        self.task.layout.addWidget(self.task_progress)
        self.task_step = _label('', 'displayNote')
        self.task.layout.addWidget(self.task_step)
        self.task.layout.addStretch(2)
        self.task.note.setWordWrap(True)
        self.task.layout.addWidget(self.task.note)
        grid.addWidget(self.task, 1, 2)
        bottom = QHBoxLayout()
        self.footer_source = _label('DENGO ROBOTICS  /  LIVE OBSERVATION', 'displaySubtitle')
        self.footer_source.setStyleSheet('color: #B0B6C0;')
        bottom.addWidget(self.footer_source)
        bottom.addStretch()
        shortcut = _label('F11  Full screen    /    Esc  Studio', 'displaySubtitle')
        shortcut.setStyleSheet('color: #B0B6C0;')
        bottom.addWidget(shortcut)
        layout.addLayout(bottom)
        self.presentation_source = None
        self.camera_preview_enabled = True
        self.set_data({})

    def set_camera_preview(self, enabled):
        self.camera_preview_enabled = bool(enabled)
        self.camera_images['left'].placeholder = 'Waiting for RGB image' if enabled else 'Camera preview off'
        self.depth_image.placeholder = 'Waiting for depth image' if enabled else 'Camera preview off'
        self.thermal_image.placeholder = 'Waiting for thermal image' if enabled else 'Camera preview off'
        if not enabled:
            self.last_display_images = {}
            self._show_camera_preview_off()

    def _show_camera_preview_off(self):
        for image in (self.camera_images['left'],self.depth_image,self.thermal_image):
            image.placeholder = 'Camera preview off'
            image.set_image(None)
            image.update()
        for label in (self.rgb_status,self.depth_status,self.thermal_status):
            label.setText('Preview off')
        for note in (self.rgb_note,self.depth_note,self.thermal_note):
            note.setText('Studio preview paused · sensor acquisition unchanged')
        self.camera.set_badge('Camera preview off',False)

    def set_robot_image(self, image):
        self.robot_image.set_image(image)

    def set_facility_image(self, image):
        """Render the facility CAD frame without changing its declared source."""
        if self.presentation_source not in ('simulation', 'measured_robot_feedback'):
            # An image can arrive before the next status tick. Clear the old
            # measured cards now instead of briefly relabelling them simulated.
            self.set_facility_state({}, {})
        self.set_robot_image(image)

    def _map_action(self, method, argument=None):
        if self.facility_map is not None:
            callback = getattr(self.facility_map, method)
            callback(argument) if argument is not None else callback()

    def _set_presentation_source(self, source):
        if source == self.presentation_source:
            return
        self.presentation_source = source
        simulated = source == 'simulation'
        aligned = source == 'measured_robot_feedback'
        # Never retain the previous source's 3-D frame or stop acknowledgement.
        self.robot_image.set_image(None)
        self.stop_status.clear()
        self.masthead_subtitle.setText('DENGO  /  FACILITY SIMULATION' if simulated else
                                       'DENGO  /  LIVE ROBOT OBSERVATORY')
        self.stage_eyebrow.setText('ANIMAL ROOM / DIGITAL SCENE' if simulated else
                                   'ROBOT / LIVE TELEMETRY')
        self.stage_badge.setText('●  SIMULATION' if simulated else '●  LIVE MIRROR')
        self.stage_title.setText('Facility simulation' if simulated else 'Robot state')
        self.footer_source.setText('DENGO / SIMULATION · NO ROBOT OUTPUT' if simulated else
                                   'DENGO ROBOTICS / LIVE OBSERVATION')
        self.camera.title.setText('Simulated captures' if simulated else 'Camera streams')
        self.odometry.title.setText('Facility route' if simulated else 'Movement & traces')
        self.sensors.title.setText('Sensor availability' if simulated else 'Body & surroundings')
        self.robot_image.placeholder = 'Waiting for facility view' if simulated else 'Waiting for live robot pose'
        self.thermal_image.placeholder = 'Thermal is not simulated' if simulated else 'Waiting for thermal image'
        self.stop_button.setText('Stop simulation' if simulated else 'Stop task')
        self.depth_scale.setVisible(not simulated)
        self.map_tools.setVisible(simulated or aligned)
        if not simulated:
            self.map_stack.setCurrentWidget(self.trail)
            self.wheel_legend.setText('4-wheel steering · blue stationary / red moving')

    def set_facility_state(self, status, frame, *, scenario='', scene=None,
                           route=None, travelled_m=0., images=None,
                           measured_snapshot=None, measured_images=None):
        """Present explicitly sourced Facility state; never manufacture validity.

        ``images`` uses the Facility capture format: rgb/depth dictionaries with
        image, captured_sim_s and target_id. Captures are explicitly snapshots,
        and unavailable physical IMU, range and thermal data remain blank.
        For measured_robot_feedback, separately supplied measured_snapshot/images
        populate live sensor cards; the frame supplies the aligned map display.
        """
        status = status if isinstance(status, dict) else {}
        frame = frame if isinstance(frame, dict) else {}
        images = images if isinstance(images, dict) else {}
        if not self.camera_preview_enabled:
            images = {}
        measured = status.get('source') == 'measured_robot_feedback'
        if measured:
            from twin_display_state import build_display_state
            from twin_modality_strip import _aged_snapshot
            snapshot = _aged_snapshot(measured_snapshot, time.monotonic_ns())
            wheel = (snapshot.get('modalities') or {}).get('wheel_odometry') or {}
            wheel_data = wheel.get('data') or {}
            odometry = dict(valid=wheel.get('valid') is True, source='wheel_odometry',
                            current=wheel_data, path_m=wheel_data.get('path_m'))
            display = build_display_state(snapshot, odometry)
            self.set_data(display, measured_images, presentation_source='measured_robot_feedback')
        else:
            self._set_presentation_source('simulation')
            self.last_display_state, self.last_display_images = {}, {}
        if self.facility_map is None:
            from animalroom_panel import FacilityMap
            self.facility_map = FacilityMap()
            self.map_stack.addWidget(self.facility_map)
        if scene is not self._facility_scene:
            self._facility_scene = scene
            self.facility_map.set_scene(scene)
        self.map_stack.setCurrentWidget(self.facility_map)
        self.facility_map.set_route(route if route is not None else status.get('waypoints_xy_m') or [])
        self.facility_map.set_progress(status)
        self.facility_map.set_obstacles(status.get('obstacles') or [])
        base = frame.get('base_pose') or {}
        xyz, q = base.get('xyz'), base.get('quaternion_wxyz')
        yaw = base.get('yaw_rad')
        if isinstance(q, (tuple, list)) and len(q) == 4 and all(_finite(v) for v in q):
            yaw = math.atan2(2*(q[0]*q[3]+q[1]*q[2]), 1-2*(q[2]*q[2]+q[3]*q[3]))
        pose_valid = (isinstance(xyz, (tuple, list)) and len(xyz) >= 2
                      and all(_finite(v) for v in xyz[:2]) and _finite(yaw))
        self.facility_map.set_pose([xyz[0], xyz[1], yaw] if pose_valid else None)
        target_id = status.get('current_target_id') or status.get('target_id')
        targets = (scene or {}).get('inspection_targets', []) + (scene or {}).get('task_targets', [])
        target = next((item for item in targets
                       if item.get('id') == target_id), None)
        self.facility_map.set_target(target.get('approach') if target else None)
        if measured:
            base_sample = snapshot.get('base_pose') or {}
            stamp = base_sample.get('source_stamp_ns')
            fresh = (pose_valid and status.get('stale') is not True and base_sample.get('valid') is True
                     and _finite(stamp) and 0 <= snapshot['captured_monotonic_ns']-stamp <= .5e9)
            state = str(status.get('state') or 'idle')
            stage = str(status.get('stage') or state).replace('_', ' ')
            self.masthead_subtitle.setText('DENGO / LABORATORY EXECUTION')
            self.stage_eyebrow.setText('REAL ROBOT / MANUALLY ALIGNED MAP')
            self.stage_badge.setText('● MEASURED' if fresh else '○ HELD VIEW')
            self.stage_title.setText('Robot in laboratory map')
            self.footer_source.setText('DENGO / MEASURED FEEDBACK · MANUAL ALIGNMENT · DRIFT REMAINS')
            self.odometry.title.setText('Aligned odometry & route')
            self.odometry.set_badge('MEASURED · manual alignment' if fresh else 'STALE / HELD MAP POSE', fresh)
            self.odometry.note.setText('Drag to pan · Scroll to zoom\nManual start alignment · odometry drift remains')
            self.path_value.setText(_number(travelled_m, 2) if fresh else '—')
            self.heading.setText('ALIGNED MAP HEADING '+(_number(math.degrees(yaw), 1, '°') if fresh else '—'))
            self.task_title.setText(str(target_id or scenario or 'Laboratory task'))
            self.task_title.setToolTip(self.task_title.text())
            self.task_status.setText(state.replace('_', ' ').capitalize()+' · '+stage)
            self.task.set_badge('PHYSICAL TASK', state not in ('completed', 'cancelled', 'failed', 'needs_replan'))
            self.task_progress.progress = status.get('progress')
            self.task_progress.setVisible(_finite(status.get('progress')))
            self.task_progress.update()
            self.task_step.setText(_number(status.get('elapsed_s'), 1, ' s elapsed'))
            self.task.note.setText(str(status.get('message') or status.get('blocked_reason') or 'Following the reviewed physical task'))
            count = display['robot'].get('feedback_count', 0)
            self.robot_status.setText(('ALIGNED ODOMETRY' if fresh else 'HELD POSE · feedback unavailable')+
                                      f' / ARM FEEDBACK {count}/14')
            self.robot_note.setText('Manual alignment does not correct drift. Missing/stale joints retain an unverified display pose.')
            self.health.setText('● MEASURED / LAB MAP' if fresh else '○ STALE FEEDBACK / HELD VIEW')
            self.stop_button.setEnabled(state in ('running', 'preparing', 'dispatching', 'dwelling',
                'capturing', 'recovering_obstacle', 'paused_obstacle', 'stopping', 'requires_intervention',
                'paused', 'blocked'))
            return
        self.path_value.setText(_number(travelled_m, 2))
        self.speed_value.setText(_number(status.get('speed_m_s'), 2))
        self.heading.setText('MAP HEADING '+(_number(math.degrees(yaw), 1, '°') if pose_valid else '—'))
        self.odometry.set_badge('SIMULATED · map frame', True)
        self.odometry.note.setText('Drag to pan · Scroll to zoom\nSimulated path · not wheel odometry')
        visible = 0
        for key, image_widget, label, note in (
                ('rgb', self.camera_images['left'], self.rgb_status, self.rgb_note),
                ('depth', self.depth_image, self.depth_status, self.depth_note)):
            capture = images.get(key)
            capture = capture if isinstance(capture, dict) else {}
            image_widget.set_image(capture.get('image'))
            available = image_widget.image is not None
            visible += int(available)
            label.setText('Sim capture' if available else 'No capture')
            label.setStyleSheet('color: '+(HEALTHY if available else AMBER)+';')
            details = ('Last capture at '+_number(capture.get('captured_sim_s'), 1, ' s')
                       +' · '+str(capture.get('target_id') or 'Facility')) if available else 'Awaiting simulated observation'
            note.setText(('MuJoCo ideal depth · ' if key == 'depth' else 'Simulated RGB · ')+details)
        self.camera.set_badge(f'{visible}/2 simulated captures', visible == 2)
        self.thermal_image.set_image(None)
        self.thermal_status.setText('Not simulated')
        self.thermal_status.setStyleSheet('color: '+MUTED+';')
        self.thermal_metrics.setText('MIN —  /  MAX —\nCENTER —')
        self.thermal_note.setText('No synthetic temperature. Measured camera and thermal data remain in Observe → Data.')
        self.chassis_plot.chassis, self.chassis_plot.distance = {}, {}
        self.chassis_plot.update()
        self.imu.data = {}
        self.imu.update()
        self.sensors.set_badge('No measured data in simulation', False)
        self.wheel_legend.setText('Physical wheel, range and IMU data are kept separate.')
        self.sensors.note.setText('This view shows the simulated scene. Open Observe → Data for measured sensors.')
        state = str(status.get('state') or 'idle')
        stage = str(status.get('stage') or 'Select a cage and plan').replace('_', ' ')
        self.task_title.setText(str(target_id or scenario or 'Facility inspection'))
        self.task_title.setToolTip(str(target_id or scenario or 'Facility inspection'))
        self.task_status.setText(state.capitalize()+' · '+stage)
        self.task_status.setStyleSheet('color: '+(HEALTHY if state == 'running' else MUTED)+';')
        self.task.set_badge('SIMULATION', state == 'running')
        self.task_progress.progress = status.get('progress')
        self.task_progress.setVisible(_finite(status.get('progress')))
        self.task_progress.update()
        count, total = status.get('completed_count'), status.get('total_targets')
        self.task_step.setText(_number(status.get('elapsed_s'), 1, ' s simulated')+
                              (f' · {count}/{total} cages complete' if type(count) is int and total else ''))
        self.task.note.setText(status.get('blocked_reason') or 'Facility planning and execution are simulated. Robot output is disconnected.')
        self.robot_status.setText('SIMULATED MAP POSE'+
                                  (f'  ·  X {xyz[0]:.2f} / Y {xyz[1]:.2f} m' if pose_valid else ' · unavailable'))
        self.robot_status.setStyleSheet('color: #86ADDF;')
        self.robot_note.setText('Kinematic scene · not measured localization or physical joint feedback')
        self.health.setText('●  SIMULATION / '+str(scenario or 'FACILITY').upper())
        self.health.setStyleSheet('color: #3E628C;')
        self.stop_button.setEnabled(state in ('running', 'paused', 'blocked'))
        if not self.camera_preview_enabled:
            self._show_camera_preview_off()

    def refresh_vision(self, *_):
        if self.presentation_source == 'simulation':
            return
        state, images = self.last_display_state, self.last_display_images
        if not self.camera_preview_enabled:
            images = {}
        camera = state.get('camera') or {}
        depth = state.get('depth') or {}
        depth_pair = (depth.get('valid') is True and depth.get('image_valid') is True
                      and depth.get('left_image_valid') is True
                      and all(images.get(key) is not None and not images[key].isNull()
                              for key in ('depth', 'depth_left')))
        left_ok = camera.get('valid') is True and (camera.get('eyes') or {}).get('left') is True
        self.camera_images['left'].set_image(images.get('depth_left') if depth_pair else images.get('left') if left_ok else None)
        self.depth_image.set_image(images.get('depth') if depth_pair else None)
        self.depth_status.setText(_number(depth.get('fps'), 1, ' fps') if depth_pair else 'Unavailable')
        self.depth_status.setStyleSheet('color: '+(HEALTHY if depth_pair else AMBER)+';')
        depth_note = depth.get('note') if depth_pair or not depth.get('valid') else 'Depth unavailable · waiting for a complete frame'
        self.depth_note.setText(depth_note or 'Depth unavailable · waiting for fresh data')
        self.depth_scale.range_m = depth.get('visualization_range_m') or [.3, 8.]
        self.depth_scale.update()
        thermal = state.get('thermal') or {}
        thermal_live = thermal.get('valid') is True and thermal.get('image_valid') is True
        self.thermal_image.set_image(images.get('thermal') if thermal_live else None)
        temperatures = thermal.get('available') is True
        values = [thermal.get(key) if temperatures else None for key in ('min_c', 'max_c', 'center_c')]
        self.thermal_metrics.setText('MIN '+_number(values[0], 1, ' °C')+'  /  MAX '+_number(values[1], 1, ' °C')
                                     +'\nCENTER '+_number(values[2], 1, ' °C'))
        rgb_visible = self.camera_images['left'].image is not None
        thermal_visible = self.thermal_image.image is not None
        self.rgb_status.setText(_number((depth if depth_pair else camera).get('fps'), 1, ' fps') if rgb_visible else 'No image')
        self.rgb_status.setStyleSheet('color: '+(HEALTHY if rgb_visible else AMBER)+';')
        self.thermal_status.setText(_number(thermal.get('fps'), 1, ' fps') if thermal_visible else 'No thermal')
        self.thermal_status.setStyleSheet('color: '+(HEALTHY if thermal_visible else AMBER)+';')
        self.rgb_note.setText('Left RGB · rectified' if depth_pair else camera.get('note') or 'Left RGB · unrectified')
        self.thermal_note.setText(thermal.get('note') or 'Waiting for fresh thermal data')
        visible_count = int(rgb_visible) + int(depth_pair) + int(thermal_visible)
        self.camera.set_badge(f'{visible_count}/3 streams', rgb_visible and depth_pair and thermal_visible)
        if not self.camera_preview_enabled:
            self._show_camera_preview_off()

    def set_data(self, state, images=None, *, presentation_source='measured'):
        self._set_presentation_source(presentation_source)
        state = state if isinstance(state, dict) else {}
        self.last_display_state, self.last_display_images = state, (images or {}) if self.camera_preview_enabled else {}
        self.refresh_vision()
        odom = state.get('odometry') or {}
        self.trail.data = odom
        self.trail.update()
        self.odometry.set_badge('Local estimate' if odom.get('valid') else 'No live data', odom.get('valid'))
        self.path_value.setText(_number(odom.get('path_m'), 2) if odom.get('valid') else '—')
        self.speed_value.setText(_number(odom.get('speed_m_s'), 2) if odom.get('valid') else '—')
        yaw = odom.get('yaw_rad')
        self.heading.setText('HEADING '+(_number(math.degrees(yaw), 1, '°') if odom.get('valid') and _finite(yaw) else '—'))
        self.odometry.note.setText(odom.get('note') or 'Wheel odometry · local position only')
        self.chassis_plot.chassis = state.get('chassis') or {}
        ranges = state.get('distance') or {}
        self.chassis_plot.distance = ranges
        self.chassis_plot.update()
        self.imu.data = state.get('imu') or {}
        self.imu.update()
        count = ranges.get('valid_count', 0)
        self.sensors.set_badge(f'{count}/4 ranges', count == 4)
        self.sensors.note.setText(ranges.get('note') or 'Directions unverified · not a complete obstacle map')
        task = state.get('task') or {}
        title = task.get('title') or 'Standing by'
        self.task_title.setText(title if len(title) <= 50 else title[:49]+'…')
        self.task_title.setToolTip(title)
        self.task_status.setText(task.get('status') or 'No motion in progress')
        self.task_status.setStyleSheet('color: '+(HEALTHY if task.get('active') else MUTED)+';')
        sources = {'gui':'Studio plan', 'gamepad':'Gamepad', 'selection':'Selection', 'unknown':'Unconfirmed'}
        self.task.set_badge(sources.get(task.get('source'), 'Observation'), task.get('active'))
        self.task_progress.progress = task.get('progress')
        self.task_progress.setVisible(_finite(task.get('progress')))
        self.task_progress.update()
        phases = {'selected':'Selected plan · not executing', 'preparing':'Preparing', 'running':'Executing',
                  'finished':'Completed', 'aborted':'Aborted', 'fault':'Review needed',
                  'unknown':'Waiting for feedback', 'manual':'Gamepad control', 'idle':'No active task'}
        phase = phases.get(task.get('phase'), '')
        step, total = task.get('step_index'), task.get('step_count')
        self.task_step.setText(phase+(f' · STEP {step+1}/{total}' if type(step) is int and total else ''))
        note = task.get('note') or 'Observation only. Open Studio to plan and control.'
        self.task.note.setText(note+('\n'+task['history'] if task.get('history') else ''))
        robot = state.get('robot') or {}
        count = robot.get('feedback_count', 0)
        enabled = robot.get('enabled_count', 0)
        self.robot_status.setText(f'ARMS {count}/14   /   ENABLED {enabled}' if count else 'Joint feedback unavailable')
        self.robot_status.setStyleSheet('color: '+('#86ADDF' if count == 14 else '#E1BA76')+';')
        self.robot_note.setText(robot.get('note') or 'Live feedback · joint mapping calibration pending')
        self.health.setText(f'●  JOINT FEEDBACK {count}/14' if count else '○  Waiting for robot data')
        self.health.setStyleSheet('color: '+(HEALTHY if count == 14 else AMBER)+';')
