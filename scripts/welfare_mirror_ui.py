"""Text-free thermal mirror presentation, with no capture or device ownership.

The host explicitly starts the canvas and supplies QImages on the Qt thread.
Images and detection boxes must already share their final, horizontally mirrored
orientation. This renderer never rotates or flips an input. Camera timestamps
are not wall clocks: ``timestamp`` is an optional monotonic *receipt* time.

The five-second glass introduction is followed by a 1.5-second crossfade only
when a fresh frame is available. Repeated frame IDs cannot keep an old frame
live. A lost feed fades back to glass, with operator diagnostics in status().
The animal-facing surface contains no text, claims, buttons, or audio.
"""
from collections import deque
from collections.abc import Mapping
import math
import time

from PySide6.QtCore import QPointF, QRectF, Qt, QTimer, Signal
from PySide6.QtGui import (QColor, QConicalGradient, QImage, QLinearGradient,
                          QPainter, QPainterPath, QPen, QRadialGradient)
from PySide6.QtWidgets import QSizePolicy, QWidget

from welfare_mirror_icons import FOOD_KINDS, draw_food_icon


def _bounded(value, low, high, default):
    try:
        value = float(value)
        return min(high, max(low, value)) if math.isfinite(value) else default
    except (TypeError, ValueError):
        return default


def _smooth(value):
    value = min(1., max(0., value))
    return value * value * (3. - 2. * value)


def _circle_path(rect):
    path = QPainterPath()
    path.addEllipse(rect)
    return path


class MirrorCanvas(QWidget):
    """A reusable mirror surface for the existing fullscreen presentation stack.

    ``start(options)`` accepts effect (plain/halo/trail/thermal/food),
    intro_s (5), fade_s (1.5), stale_after_s (.6). The clock is injectable.
    ``set_frame`` accepts final-orientation QImage and an optional unique frame_id.
    Detections are rectangles: {bbox: [x,y,w,h], normalized: True/False}, or
    {bbox: [x1,y1,x2,y2], bbox_format: 'xyxy', normalized: True/False}.
    Bare four-item sequences use normalized xywh. No interpretation of identity,
    species, emotion, or facial landmarks is performed here.

    ``set_camera_state`` accepts a source status dict with live/reason/message.
    A false live value invalidates the displayed feed immediately, even before
    the canvas's own age limit. Host polling and capture are outside this class.
    """

    exit_requested = Signal()
    status_changed = Signal(dict)
    EFFECTS = ('plain', 'halo', 'trail', 'thermal', 'food')

    def __init__(self, parent=None, *, clock=None):
        super().__init__(parent)
        self._clock = clock or time.monotonic
        self.active = False
        self.image = QImage()
        self.effect = 'plain'
        self.cover = True
        self._thermal_image = QImage()
        self._thermal_palette = self._make_thermal_palette()
        self._static_background = QImage()
        self.intro_s = 5.
        self.fade_s = 1.5
        self.stale_after_s = .6
        self._started_at = 0.
        self._received_at = None
        self._frame_id = None
        self._sequence = 0
        self._source_ok = False
        self._source_reason = 'not_started'
        self._source_message = ''
        self._invalidated_at = 0.
        self._alpha = 0.
        self._fade_from = 0.
        self._fade_to = 0.
        self._fade_started = 0.
        self._fade_duration = self.fade_s
        self._boxes = []
        self._box_targets = []
        self._detection_at = None
        self._detection_strength = 0.
        self._last_advanced = self._clock()
        self._trail = deque(maxlen=36)
        self._manual_until = 0.
        self._manual_full_frame = False
        self._last_status_signature = None
        self.setMinimumSize(100, 100)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.setAttribute(Qt.WidgetAttribute.WA_OpaquePaintEvent)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self.setCursor(Qt.CursorShape.BlankCursor)
        self.timer = QTimer(self)
        self.timer.setTimerType(Qt.TimerType.PreciseTimer)
        self.timer.setInterval(33)
        self.timer.timeout.connect(self._tick)

    def start(self, options=None, **settings):
        options = dict(options or {})
        options.update(settings)
        self.stop()
        self.intro_s = _bounded(options.get('intro_s', 5.), 0., 30., 5.)
        self.fade_s = _bounded(options.get('fade_s', 1.5), .1, 5., 1.5)
        self.stale_after_s = _bounded(options.get('stale_after_s', .6), .1, 5., .6)
        # A centered, isotropic cover crop fills the circular glass. Retain the
        # attribute for host compatibility; a portrait must never become oval.
        self.cover = True
        self.set_effect(options.get('effect', 'plain'))
        self.active = True
        self._started_at = self._clock()
        self._last_advanced = self._started_at
        self._fade_started = self._started_at
        self._source_reason = 'waiting_frame'
        self.timer.start()
        self._publish_status()
        self.update()

    def stop(self):
        self.timer.stop()
        self.active = False
        self.image = QImage()
        self._thermal_image = QImage()
        self._static_background = QImage()
        self._received_at = None
        self._frame_id = None
        self._source_ok = False
        self._source_reason = 'not_started'
        self._source_message = ''
        self._alpha = self._fade_from = self._fade_to = 0.
        self._boxes.clear()
        self._box_targets.clear()
        self._detection_at = None
        self._detection_strength = 0.
        self._trail.clear()
        self._manual_until = 0.
        self._manual_full_frame = False
        self._publish_status()
        self.update()

    def set_effect(self, effect):
        aliases = {'mirror': 'plain', 'none': 'plain', 'glow': 'halo',
                   'outline': 'halo', 'highlight': 'halo', 'sparkle': 'trail'}
        effect = aliases.get(str(effect), str(effect))
        self.effect = effect if effect in self.EFFECTS else 'plain'
        if self.effect != 'trail':
            self._trail.clear()
        self.update()

    def trigger_effect(self, effect=None, *, duration_s=2.5, full_frame=True):
        """Operator-triggered gentle effect; full-frame mode needs no detection."""
        if not self.active:
            return False
        if effect is not None:
            self.set_effect(effect)
        if self.effect == 'plain':
            self.set_effect('halo')
        self._manual_until = self._clock() + _bounded(duration_s, .25, 10., 2.5)
        self._manual_full_frame = bool(full_frame)
        self.update()
        return True

    def set_camera_state(self, state):
        if not self.active or not isinstance(state, Mapping):
            return
        now = self._clock()
        self._advance(now)
        self._source_message = str(state.get('message', ''))
        self._source_reason = str(state.get('reason', 'live' if state.get('live') else 'unavailable'))
        if not state.get('live', False):
            if self._source_ok:
                self._invalidated_at = now
            self._source_ok = False
            self._boxes.clear()
            self._box_targets.clear()
            self._detection_strength = 0.
            self._trail.clear()
        # Only a newly supplied valid frame may restore freshness.
        self._advance(now)
        self._publish_status()
        self.update()

    def set_frame(self, image, frame_id=None, detections=None, timestamp=None, state=None):
        """Copy a new frame; return False for inactive, invalid, or duplicate input."""
        if not self.active:
            return False
        now = self._clock()
        self._advance(now)
        if isinstance(state, Mapping) and not state.get('live', True):
            self.set_camera_state(state)
            return False
        if image is None or not isinstance(image, QImage) or image.isNull():
            self.set_camera_state({'live': False, 'reason': 'missing_frame',
                                   'message': 'No usable thermal frame'})
            return False
        if frame_id is not None and self._received_at is not None and frame_id == self._frame_id:
            if detections is not None and self._fresh(now):
                self.set_detections(detections)
            self._publish_status()
            return False
        self._sequence += 1
        self._frame_id = frame_id if frame_id is not None else self._sequence
        self.image = image.convertToFormat(QImage.Format.Format_Grayscale8).copy()
        self._thermal_image = self.image.copy()
        self._thermal_image.reinterpretAsFormat(QImage.Format.Format_Indexed8)
        self._thermal_image.setColorTable(self._thermal_palette)
        # Reject future receipt times and bound invalid user input to now.
        receipt = _bounded(timestamp, 0., now, now) if timestamp is not None else now
        self._received_at = receipt
        self._source_ok = True
        self._source_reason = 'live'
        self._source_message = str(state.get('message', '')) if isinstance(state, Mapping) else ''
        if detections is not None:
            self.set_detections(detections)
        self._advance(now)
        self._publish_status()
        self.update()
        return True

    def set_detections(self, detections, timestamp=None):
        """Update bounded rectangle effects using final-image coordinates."""
        boxes = []
        if self.image.isNull():
            self._box_targets = boxes
            return
        for detection in list(detections or [])[:8]:
            item = detection if isinstance(detection, Mapping) else {'bbox': detection}
            values = item.get('bbox', item.get('box', []))
            if not isinstance(values, (tuple, list)) or len(values) != 4:
                continue
            try:
                x, y, w, h = map(float, values)
            except (ValueError, TypeError):
                continue
            if not all(math.isfinite(v) for v in (x, y, w, h)):
                continue
            if item.get('bbox_format') == 'xyxy':
                w, h = w-x, h-y
            if not item.get('normalized', True):
                x, w = x/self.image.width(), w/self.image.width()
                y, h = y/self.image.height(), h/self.image.height()
            box = QRectF(x, y, w, h).intersected(QRectF(0., 0., 1., 1.))
            if box.width() > 0. and box.height() > 0.:
                boxes.append(box)
        now = self._clock()
        self._advance(now)
        self._box_targets = boxes
        self._detection_at = _bounded(timestamp, 0., now, now) if timestamp is not None else now
        if boxes and len(boxes) != len(self._boxes):
            self._boxes = [QRectF(box) for box in boxes]
            self._detection_strength = 0.
        self.update()

    def _fresh(self, now):
        return bool(self.active and self._source_ok and self._received_at is not None
                    and 0. <= now-self._received_at <= self.stale_after_s)

    def _fade_value(self, now):
        progress = _smooth((now-self._fade_started)/self._fade_duration)
        return self._fade_from + (self._fade_to-self._fade_from)*progress

    def _advance(self, now):
        if not self.active:
            self._alpha = 0.
            return
        intro_end = self._started_at+self.intro_s
        desired = float(now >= intro_end and self._fresh(now))
        if desired != self._fade_to:
            if desired:
                transition_time = max(intro_end, self._received_at)
                duration = self.fade_s
            else:
                transition_time = (self._received_at+self.stale_after_s
                                   if self._source_ok else self._invalidated_at)
                duration = .65
            transition_time = min(now, max(self._fade_started, transition_time))
            self._fade_from = self._fade_value(transition_time)
            self._fade_started = transition_time
            self._fade_to = desired
            self._fade_duration = duration
        self._alpha = self._fade_value(now)
        delta = max(0., now-self._last_advanced)
        self._last_advanced = now
        detection_fresh = (self._fresh(now) and self._detection_at is not None
                           and 0. <= now-self._detection_at <= .8 and bool(self._box_targets))
        follow = 1.-math.exp(-delta/.16)
        if detection_fresh:
            for box, target in zip(self._boxes, self._box_targets):
                box.setRect(*(a+(b-a)*follow for a, b in zip(
                    (box.x(), box.y(), box.width(), box.height()),
                    (target.x(), target.y(), target.width(), target.height()))))
        self._detection_strength += (float(detection_fresh)-self._detection_strength)*follow
        if detection_fresh and self.effect == 'trail' and self._boxes:
            target = max(self._boxes, key=lambda box: box.width()*box.height())
            if not self._trail or now-self._trail[-1][0] >= .05:
                self._trail.append((now, target.center()))
        while self._trail and now-self._trail[0][0] > 1.8:
            self._trail.popleft()

    def status(self):
        now = self._clock()
        self._advance(now)
        fresh = self._fresh(now)
        if not self.active:
            phase = 'inactive'
        elif now < self._started_at+self.intro_s:
            phase = 'glass_intro'
        elif not fresh:
            phase = 'stale' if self._received_at is not None and self._source_ok else 'waiting_frame'
            if self._source_reason not in ('not_started', 'waiting_frame', 'live'):
                phase = 'camera_unavailable'
        else:
            phase = 'live' if self._alpha >= .999 else 'crossfade'
        return {
            'active': self.active, 'phase': phase,
            'live': fresh and self._alpha > 0., 'frame_fresh': fresh,
            'frame_id': self._frame_id,
            'frame_age_s': None if self._received_at is None else max(0., now-self._received_at),
            'alpha': round(self._alpha, 4), 'effect': self.effect,
            'camera_reason': 'stale' if self._source_ok and not fresh else self._source_reason,
            'camera_message': self._source_message,
            'detections': len(self._box_targets) if fresh and self._detection_at is not None
                          and now-self._detection_at <= .8 else 0,
            'manual_effect': self.active and now < self._manual_until,
            'timer_active': self.timer.isActive(),
            'orientation': 'supplied_by_host',
        }

    def _publish_status(self):
        current = self.status()
        signature = tuple(current[key] for key in ('active', 'phase', 'live', 'frame_fresh',
                           'camera_reason', 'camera_message', 'effect', 'manual_effect'))
        if signature != self._last_status_signature:
            self._last_status_signature = signature
            self.status_changed.emit(current)

    def _tick(self):
        self._publish_status()
        self.update()

    def mirror_geometry(self):
        """Concentric circles sized to the shorter screen dimension."""
        rect = QRectF(self.rect())
        diameter = min(rect.width(), rect.height())*.91
        outer = QRectF(rect.center().x()-diameter/2., rect.center().y()-diameter/2.,
                       diameter, diameter)
        frame_width = max(7., diameter*.029)
        radius = diameter/2.
        return outer, outer.adjusted(frame_width, frame_width, -frame_width, -frame_width), radius, frame_width

    def image_rect(self):
        if self.image.isNull():
            return QRectF()
        _, inner, _, _ = self.mirror_geometry()
        ratio = max(inner.width()/self.image.width(), inner.height()/self.image.height())
        width, height = self.image.width()*ratio, self.image.height()*ratio
        return QRectF(inner.center().x()-width/2, inner.center().y()-height/2, width, height)

    @staticmethod
    def _gradient(rect, stops):
        gradient = QLinearGradient(rect.topLeft(), rect.bottomRight())
        for position, color in stops:
            gradient.setColorAt(position, QColor(color))
        return gradient

    def _paint_glass(self, painter, inner, radius, now):
        painter.fillPath(_circle_path(inner), self._gradient(inner, [
            (0., '#BCC4C8'), (.19, '#D8DDDF'), (.42, '#9FAAAF'),
            (.62, '#BAC2C5'), (.84, '#DFE3E3'), (1., '#A6B0B4')]))
        # Broad soft diagonal light bands suggest reflected room light without
        # inventing a scene or displaying a synthetic animal reflection.
        sweep = QLinearGradient(inner.left(), inner.bottom(), inner.right(), inner.top())
        for pos, alpha in ((0., 0), (.18, 0), (.28, 34), (.34, 44), (.40, 2),
                           (.57, 0), (.67, 49), (.73, 58), (.82, 0), (1., 0)):
            sweep.setColorAt(pos, QColor(255, 255, 255, alpha))
        painter.fillRect(inner, sweep)
        shade = QLinearGradient(inner.topLeft(), inner.bottomLeft())
        shade.setColorAt(0., QColor(255, 255, 255, 35))
        shade.setColorAt(.4, QColor(255, 255, 255, 0))
        shade.setColorAt(1., QColor(28, 40, 47, 34))
        painter.fillRect(inner, shade)

    def _paint_frame(self, painter, outer, inner, radius, width):
        # Concentric rolled-metal rim, a dark inner bevel, and restrained arcs.
        # Gradients stay in Qt's raster painter; no textures or shader contexts.
        painter.setBrush(Qt.BrushStyle.NoBrush)
        for offset, alpha in ((12., 8), (7., 14), (3., 24)):
            painter.setPen(QPen(QColor(222, 187, 139, alpha), 2.))
            painter.drawEllipse(outer.adjusted(-offset, -offset, offset, offset))
        metal = QConicalGradient(outer.center(), 30.)
        for pos, color in ((0., '#FFF4D9'), (.12, '#A08561'), (.23, '#F5E7CE'),
                           (.36, '#D4BE99'), (.5, '#62574A'), (.63, '#B49B76'),
                           (.75, '#F8EEDC'), (.88, '#B0AAA0'), (1., '#FFF4D9')):
            metal.setColorAt(pos, QColor(color))
        painter.fillPath(_circle_path(outer), metal)
        for inset, color, pen_width in ((.8, '#DDD0B8', 1.),
                                       (width*.22, '#6F604E', 1.),
                                       (width*.33, '#F5E4C7', 1.2),
                                       (width*.77, '#9A876B', 1.)):
            painter.setPen(QPen(QColor(color), pen_width))
            painter.drawEllipse(outer.adjusted(inset, inset, -inset, -inset))
        painter.setPen(QPen(QColor('#302F30'), 3.5))
        painter.drawEllipse(inner.adjusted(-1.7, -1.7, 1.7, 1.7))
        painter.setPen(QPen(QColor(255, 245, 223, 200), 1.2))
        painter.drawArc(outer.adjusted(3., 3., -3., -3.), 35*16, 98*16)
        painter.setPen(QPen(QColor(255, 242, 216, 110), 1.))
        painter.drawArc(inner.adjusted(-3.2, -3.2, 3.2, 3.2), 205*16, 86*16)

    @staticmethod
    def _map_box(box, target):
        return QRectF(target.left()+box.x()*target.width(),
                      target.top()+box.y()*target.height(),
                      box.width()*target.width(), box.height()*target.height())

    @staticmethod
    def _make_thermal_palette():
        """Display-only false color from normalized grayscale, not a thermometer."""
        stops = [(0, (15, 9, 33)), (45, (64, 27, 102)), (95, (147, 40, 103)),
                 (145, (220, 68, 58)), (195, (249, 137, 41)),
                 (235, (255, 211, 123)), (255, (255, 246, 215))]
        palette = []
        for level in range(256):
            for (a, ca), (b, cb) in zip(stops, stops[1:]):
                if a <= level <= b:
                    ratio = (level-a)/(b-a)
                    palette.append(QColor(*(round(x+(y-x)*ratio) for x,y in zip(ca,cb))).rgba())
                    break
        return palette

    @staticmethod
    def _paint_halo(painter, rect, strength):
        painter.save()
        painter.translate(rect.center())
        painter.scale(max(1., rect.width())*.72, max(1., rect.height())*.72)
        glow = QRadialGradient(QPointF(0., 0.), 1.)
        for pos, alpha in ((0., 0), (.38, 0), (.68, 50), (.83, 17), (1., 0)):
            glow.setColorAt(pos, QColor(255, 211, 151, int(alpha*strength)))
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(glow)
        painter.drawEllipse(QRectF(-1., -1., 2., 2.))
        painter.restore()

    def _paint_thermal_spotlight(self, painter, target, boxes, strength):
        if self._thermal_image.isNull():
            return
        # A feathered elliptical mask at native sensor resolution (192x256).
        # No large screen-sized compositing buffer and no rectangular boundary.
        mask = QImage(self.image.size(), QImage.Format.Format_ARGB32_Premultiplied)
        mask.fill(Qt.GlobalColor.transparent)
        mp = QPainter(mask)
        mp.setRenderHint(QPainter.RenderHint.Antialiasing)
        mp.setPen(Qt.PenStyle.NoPen)
        for box in boxes[:3]:
            center = QPointF((box.center().x()-target.left())/target.width()*mask.width(),
                             (box.center().y()-target.top())/target.height()*mask.height())
            rx = max(1., box.width()/target.width()*mask.width()*.68)
            ry = max(1., box.height()/target.height()*mask.height()*.68)
            mp.save()
            mp.translate(center)
            mp.scale(rx, ry)
            feather = QRadialGradient(QPointF(), 1.)
            feather.setColorAt(0., QColor(255,255,255,255))
            feather.setColorAt(.58, QColor(255,255,255,255))
            feather.setColorAt(.82, QColor(255,255,255,125))
            feather.setColorAt(1., QColor(255,255,255,0))
            mp.setBrush(feather)
            mp.drawEllipse(QRectF(-1.,-1.,2.,2.))
            mp.restore()
        mp.setCompositionMode(QPainter.CompositionMode.CompositionMode_SourceIn)
        mp.drawImage(QPointF(), self._thermal_image)
        mp.end()
        painter.save()
        painter.setOpacity(max(0., min(1., strength)))
        painter.drawImage(target, mask)
        painter.restore()

    def _paint_food(self, painter, inner, boxes, strength, now):
        if not boxes:
            return
        focus = max(boxes, key=lambda box: box.width()*box.height())
        size = inner.width()*.078
        radius = inner.width()/2.-size*.85
        cx, cy = focus.center().x(), focus.center().y()
        rx = max(inner.width()*.23, min(inner.width()*.39, focus.width()*.68))
        ry = max(inner.height()*.25, min(inner.height()*.39, focus.height()*.65))
        phase = (now-self._started_at)*.17
        for i in range(6):
            angle = phase + i*math.tau/6.
            x = cx+rx*math.cos(angle)
            y = cy+ry*math.sin(angle)+size*.12*math.sin(phase*2.+i)
            dx,dy = x-inner.center().x(), y-inner.center().y()
            distance = math.hypot(dx,dy)
            if distance > radius:
                x,y = inner.center().x()+dx*radius/distance, inner.center().y()+dy*radius/distance
            draw_food_icon(painter,FOOD_KINDS[i%len(FOOD_KINDS)],QPointF(x,y),size,
                           rotation=9.*math.sin(phase*1.5+i),opacity=strength*.92)

    def _paint_effects(self, painter, inner, now):
        if self.effect == 'plain':
            return
        manual = now < self._manual_until and self._manual_full_frame
        fresh = self._fresh(now)
        target = self.image_rect()
        strength = min(1., self._alpha)*self._detection_strength if fresh else 0.
        if manual:
            # A manual glass effect is possible even when a camera is unavailable.
            strength = min(1., (self._manual_until-now)/.4)
            d = inner.width()*.48
            boxes = [QRectF(inner.center().x()-d/2.,inner.center().y()-d/2.,d,d)]
        else:
            boxes = [self._map_box(box, target) for box in self._boxes] if strength else []
            boxes = [box for box in boxes if box.intersects(inner)]
        if self.effect == 'halo':
            for box in boxes:
                self._paint_halo(painter, box, strength)
            return
        if self.effect == 'thermal':
            self._paint_thermal_spotlight(painter, target, boxes, strength)
            return
        if self.effect == 'food':
            self._paint_food(painter, inner, boxes, strength, now)
            return
        # Trails fade smoothly; no random flicker or per-frame object creation.
        painter.setPen(Qt.PenStyle.NoPen)
        if manual:
            perimeter = boxes[0]
            for index in range(9):
                phase = ((now-self._started_at)*.035 + index/9.) % 1.
                angle = phase*math.tau
                point = QPointF(perimeter.center().x()+perimeter.width()*.47*math.cos(angle),
                                perimeter.center().y()+perimeter.height()*.46*math.sin(angle))
                painter.setBrush(QColor(255, 231, 178, int(90*strength)))
                painter.drawEllipse(point, 2.2, 2.2)
        elif fresh:
            for stamp, point in self._trail:
                fade = max(0., 1.-(now-stamp)/1.8)*strength
                mapped = QPointF(target.left()+point.x()*target.width(),
                                 target.top()+point.y()*target.height())
                painter.setBrush(QColor(255, 224, 163, int(48*fade)))
                painter.drawEllipse(mapped, 7.*fade+1., 7.*fade+1.)
                painter.setBrush(QColor(255, 241, 204, int(115*fade)))
                painter.drawEllipse(mapped, 2.*fade+1., 2.*fade+1.)

    def paintEvent(self, event):
        now = self._clock()
        self._advance(now)
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor('#000000'))
        if not self.active:
            return
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform)
        outer, inner, radius, width = self.mirror_geometry()
        if self._static_background.size() != self.size():
            # The metallic rim and reflective glass do not animate. Rasterize
            # once per size instead of recomputing gradients at every 30 Hz tick.
            self._static_background = QImage(self.size(), QImage.Format.Format_RGB32)
            self._static_background.fill(QColor('#000000'))
            background = QPainter(self._static_background)
            background.setRenderHint(QPainter.RenderHint.Antialiasing)
            self._paint_frame(background, outer, inner, radius, width)
            background.setClipPath(_circle_path(inner))
            self._paint_glass(background, inner, radius-width, now)
            background.end()
        painter.drawImage(QPointF(), self._static_background)
        painter.save()
        painter.setClipPath(_circle_path(inner))
        if not self.image.isNull() and self._alpha > 0.:
            painter.setOpacity(self._alpha)
            painter.drawImage(self.image_rect(), self.image)
            painter.setOpacity(1.)
        self._paint_effects(painter, inner, now)
        # A very slight top-edge light remains on the live image as the glass lip.
        painter.setPen(QPen(QColor(255, 255, 255, 24), 1.))
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawEllipse(inner.adjusted(.7, .7, -.7, -.7))
        painter.restore()

    def keyPressEvent(self, event):
        if event.key() == Qt.Key.Key_Escape:
            self.exit_requested.emit()
            event.accept()
        else:
            super().keyPressEvent(event)

    def closeEvent(self, event):
        was_active = self.active
        self.stop()
        if was_active:
            self.exit_requested.emit()
        event.accept()


# The canvas is embedded in the host's existing fullscreen stack, not a second
# independently managed window. The alias keeps simple host integrations clear.
MirrorPresentation = MirrorCanvas
