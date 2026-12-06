#!/usr/bin/env python3
"""Compact, read-only measured sensor cards for the robot dashboard.

Callers supply snapshots and decoded QImages. No devices, files, services,
simulation outputs or control interfaces are opened by these widgets.
"""
import math
import time

from PySide6.QtCore import Qt, QPointF, QRectF, QSize
from PySide6.QtGui import QColor, QFont, QImage, QPainter, QPen, QPixmap, QPolygonF
from PySide6.QtWidgets import QWidget, QSizePolicy

from twin_display_state import build_display_state


FRESHNESS_S = .5
_DIRECTIONS = ('front', 'right', 'rear', 'left')


def _dict(value):
    return value if isinstance(value, dict) else {}


def _finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _fresh_stamp(record, now):
    stamp = _dict(record).get('source_stamp_ns')
    return bool(_finite(now) and _finite(stamp) and 0 <= now-stamp <= FRESHNESS_S*1e9)


def _image(images, key):
    image = _dict(images).get(key)
    if isinstance(image, dict):
        image = image.get('image')
    return image if isinstance(image, QImage) and not image.isNull() else None


def _aged_snapshot(snapshot, now):
    """Age image and individual channel timestamps, without mutating input."""
    snapshot = _dict(snapshot)
    result = dict(snapshot, captured_monotonic_ns=now)
    result['image_refs'] = {
        key: dict(_dict(ref), valid=_dict(ref).get('valid') is True and _fresh_stamp(ref, now))
        for key, ref in _dict(snapshot.get('image_refs')).items()}
    modalities = dict(_dict(snapshot.get('modalities')))
    ranges = dict(_dict(modalities.get('distance')))
    ranges['channels'] = {
        key: dict(_dict(channel), valid=_dict(channel).get('valid') is True and _fresh_stamp(channel, now))
        for key, channel in _dict(ranges.get('channels')).items()}
    modalities['distance'] = ranges
    result['modalities'] = modalities
    return result


class ModalityCard(QWidget):
    """One square-friendly sensor card; graphics never emit motion signals."""
    def __init__(self, kind, parent=None):
        super().__init__(parent)
        if kind not in ('rgb', 'thermal', 'depth', 'ranges'):
            raise ValueError('Unknown sensor-card kind')
        self.kind = kind
        self.setObjectName('modalityCard_'+kind)
        self.setMinimumSize(120, 160)
        policy = QSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        policy.setHeightForWidth(True)
        self.setSizePolicy(policy)
        self.state = {}
        self.image = None
        self._image_key = None
        self._scaled_key = None
        self._scaled_image = None
        self._scale_count = 0

    def sizeHint(self):
        return QSize(220, 220)

    def heightForWidth(self, width):
        return max(160, min(260, width))

    def set_data(self, state, image=None):
        image = image if isinstance(image, QImage) and not image.isNull() else None
        key = image.cacheKey() if image is not None else None
        changed = state != self.state or key != self._image_key
        if key != self._image_key:
            self.image = QImage(image) if image is not None else None
            self._image_key = key
            self._scaled_key = self._scaled_image = None
        self.state = state
        self.setToolTip(state.get('note', ''))
        self.setAccessibleName(state.get('title', self.kind))
        self.setAccessibleDescription(' · '.join(str(state.get(key, '')) for key in ('label', 'primary', 'secondary')))
        if changed:
            self.update()

    def _font(self, painter, points, bold=False):
        font = QFont(self.font())
        font.setPointSizeF(points)
        font.setBold(bold)
        painter.setFont(font)

    def _text(self, painter, rect, text, color='#D8E1E5', points=9., bold=False, align=Qt.AlignmentFlag.AlignLeft):
        self._font(painter, points, bold)
        painter.setPen(QColor(color))
        text = painter.fontMetrics().elidedText(str(text), Qt.TextElideMode.ElideRight, max(1, int(rect.width())))
        painter.drawText(rect, align | Qt.AlignmentFlag.AlignVCenter, text)

    def _draw_image(self, painter, rect):
        painter.fillRect(rect, QColor('#080C0F'))
        if self.image is None:
            self._text(painter, rect, self.state.get('placeholder','No current frame'), '#7D8C95', 8.5,
                       align=Qt.AlignmentFlag.AlignCenter)
            return
        ratio = self.devicePixelRatioF()
        key = (self._image_key, round(rect.width()*ratio), round(rect.height()*ratio), ratio)
        if key != self._scaled_key:
            self._scaled_image = QPixmap.fromImage(self.image).scaled(
                max(1, key[1]), max(1, key[2]), Qt.AspectRatioMode.KeepAspectRatio,
                Qt.TransformationMode.SmoothTransformation)
            self._scaled_image.setDevicePixelRatio(ratio)
            self._scaled_key = key
            self._scale_count += 1
        pixmap = self._scaled_image
        painter.drawPixmap(QPointF(rect.center().x()-pixmap.width()/ratio/2,
                                  rect.center().y()-pixmap.height()/ratio/2), pixmap)

    def _draw_ranges(self, painter, rect):
        center = rect.center()
        radius = min(rect.width(), rect.height())*.26
        arc = QRectF(center.x()-radius, center.y()-radius, radius*2, radius*2)
        channels = _dict(self.state.get('channels'))
        for index, (name, label, dx, dy) in enumerate((
                ('front', 'FRONT', 0, -.42), ('right', 'RIGHT', .32, 0),
                ('rear', 'REAR', 0, .42), ('left', 'LEFT', -.32, 0))):
            channel = _dict(channels.get(name))
            distance = channel.get('distance_m') if channel.get('valid') is True else None
            color = '#4B5962' if distance is None else '#FF7D6B' if distance < .2 else '#FFD166' if distance < .4 else '#86ADDF'
            pen = QPen(QColor(color), 4.)
            pen.setCapStyle(Qt.PenCapStyle.RoundCap)
            painter.setPen(pen)
            painter.setBrush(Qt.BrushStyle.NoBrush)
            painter.drawArc(arc, int((90-index*90-27)*16), 54*16)
            px, py = center.x()+dx*rect.width(), center.y()+dy*rect.height()
            width = min(58., rect.width()*.45)
            self._text(painter, QRectF(px-width/2, py-13, width, 12), label, '#8B9DA6', 6.5,
                       align=Qt.AlignmentFlag.AlignCenter)
            self._text(painter, QRectF(px-width/2, py-1, width, 15),
                       '—' if distance is None else f'{distance:.2f} m', color, 8., True,
                       align=Qt.AlignmentFlag.AlignCenter)
        body = QRectF(center.x()-9, center.y()-12, 18, 24)
        painter.setPen(QPen(QColor('#A4B3BC'), 1.))
        painter.setBrush(QColor('#26343D'))
        painter.drawRoundedRect(body, 4, 4)
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QColor('#DCE5E9'))
        painter.drawPolygon(QPolygonF([QPointF(center.x(), center.y()-6),
                                       QPointF(center.x()-4, center.y()+2),
                                       QPointF(center.x()+4, center.y()+2)]))

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.setPen(QPen(QColor('#2E3B43'), 1))
        painter.setBrush(QColor('#11191E'))
        painter.drawRoundedRect(QRectF(self.rect()).adjusted(.5, .5, -.5, -.5), 11, 11)
        state = self.state
        width, height = self.width(), self.height()
        self._text(painter, QRectF(10, 7, width-20, 20), state.get('title', ''), points=10., bold=True)
        self._text(painter, QRectF(10, 28, width-20, 13), state.get('label', 'REAL SENSOR · UNAVAILABLE'),
                   '#86ADDF' if state.get('valid') else '#9CA7AE', 7.)
        content = QRectF(9, 48, width-18, max(35, height-98))
        if self.kind == 'ranges':
            self._draw_ranges(painter, content)
        else:
            self._draw_image(painter, content)
        self._text(painter, QRectF(10, height-43, width-20, 18), state.get('primary', ''), points=9., bold=True)
        self._text(painter, QRectF(10, height-24, width-20, 15), state.get('secondary', ''), '#9AAEB9', 7.5)
        painter.end()


class ModalityCards:
    """Four independent cards to place around the dashboard's central map.

    ``widgets`` is keyed rgb/thermal/depth/ranges; matching attributes are also
    provided. ``set_measured(snapshot, images, now_ns=None)`` uses the local
    monotonic clock, or an explicit clock for deterministic offline tests.
    ``images`` contains decoded left/depth/depth_left/thermal QImages. The left
    RGB source stays independent of depth health. Temperature is sensor data,
    never inferred from the palette. ``state`` exposes the displayed values.
    """
    def __init__(self, parent=None):
        self.widgets = {name: ModalityCard(name, parent) for name in ('rgb', 'thermal', 'depth', 'ranges')}
        for name, card in self.widgets.items():
            setattr(self, name, card)
        self.state = {}
        self.camera_preview_enabled = True
        self.set_measured({})

    def set_camera_preview(self, enabled):
        self.camera_preview_enabled = bool(enabled)
        if not enabled:
            for key in ('rgb','depth','thermal'):
                state = dict(self.state.get(key,{}),image_valid=False,
                             label='CAMERA PREVIEW · OFF',placeholder='Preview off')
                if key != 'thermal':state['valid'] = False
                self.state[key] = state
                self.widgets[key].set_data(state,None)

    def set_measured(self, snapshot, images=None, now_ns=None):
        now = time.monotonic_ns() if now_ns is None else now_ns
        original = _dict(snapshot)
        snapshot = _aged_snapshot(original, now)
        display = build_display_state(snapshot, {})
        refs = snapshot['image_refs']
        sources = _dict(original.get('modalities'))

        def image_for(key, valid):
            return _image(images, key) if self.camera_preview_enabled and valid and _dict(refs.get(key)).get('valid') is True else None

        def label(source, valid, prefix='REAL SENSOR'):
            stamp = _dict(sources.get(source)).get('source_stamp_ns')
            stale = _finite(now) and _finite(stamp) and now-stamp > FRESHNESS_S*1e9
            return prefix+' · '+('LIVE' if valid else 'STALE' if stale else 'UNAVAILABLE')

        camera = display['camera']
        rgb_image = image_for('left', camera['valid'])
        rgb_valid = rgb_image is not None
        fps = camera.get('fps')
        rgb = dict(source='measured', title='MONO RGB', valid=rgb_valid, image_valid=rgb_valid,
                   label=label('zed', rgb_valid), primary='ZED · left camera',
                   secondary=f'{fps:.1f} fps · unrectified' if rgb_valid and _finite(fps) else 'No current camera frame',
                   note='Real left RGB camera. Independent from depth estimation.')

        thermal = dict(display['thermal'])
        thermal_image = image_for('thermal', thermal['valid'])
        if thermal['available']:
            center = thermal['center_c']
            primary = f'{center:.1f} °C · center' if center is not None else 'Center unavailable'
            secondary = f'{thermal["min_c"]:.1f}–{thermal["max_c"]:.1f} °C · '+('verified' if thermal['calibration_verified'] else 'unverified')
        else:
            primary, secondary = 'Temperature unavailable', 'Sensor image only' if thermal_image is not None else 'No current thermal data'
        thermal.update(source='measured', title='THERMAL', image_valid=thermal_image is not None,
                       label=label('thermal', thermal['valid']), primary=primary, secondary=secondary)

        depth = dict(display['depth'])
        depth_image = image_for('depth', depth['valid'])
        depth_valid = depth['valid'] and depth_image is not None
        low, high = depth['visualization_range_m']
        depth.update(source='measured', title='STEREO DEPTH', valid=depth_valid, image_valid=depth_valid,
                     label=label('zed_depth', depth_valid, 'REAL ESTIMATE'),
                     primary=f'{low:g}–{high:g} m display range' if depth_valid else 'Depth unavailable',
                     secondary='Stereo · accuracy unverified' if depth_valid else 'No current depth frame')

        distance = display['distance']
        channels = {channel['name']: dict(channel) for channel in distance['channels']}
        count = distance['valid_count']
        ranges = dict(source='measured', title='FOUR-WAY RANGE', valid=count > 0, channels=channels,
                      valid_count=count, direction_verified=distance['direction_verified'],
                      label=label('distance', count > 0), primary=f'{count} / 4 current sensors',
                      secondary='Directions verified' if distance['direction_verified'] else 'Direction mapping unverified',
                      note='Four measured beams, not a complete obstacle map. Missing values stay unavailable.')
        self.state = dict(rgb=rgb, thermal=thermal, depth=depth, ranges=ranges)
        if not self.camera_preview_enabled:
            for key in ('rgb','thermal','depth'):
                self.state[key].update(label='CAMERA PREVIEW · OFF',placeholder='Preview off',
                                       image_valid=False,note='Studio previews paused; shared sensors and telemetry remain active.')
        for key, image in (('rgb', rgb_image), ('thermal', thermal_image), ('depth', depth_image), ('ranges', None)):
            self.widgets[key].set_data(self.state[key], image)


__all__ = ['ModalityCards', 'ModalityCard', 'FRESHNESS_S']
