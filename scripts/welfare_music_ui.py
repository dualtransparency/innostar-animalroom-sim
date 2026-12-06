"""Animal-facing, articulated music characters drawn with native Qt paths.

No timer, decoder, file access or devices are owned by the renderer. The host
supplies continuous animation_time_s across tracks. Motion is decorative
choreography, not speech recognition, lip synchronization or an audio meter.
"""
from pathlib import Path
import math

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QImage, QPainter, QPainterPath, QPen


class MusicPlayerArtwork:
    """A text-free shared frame with independent gently moving body parts.

    Shapes are native paths, not transformed screenshots. Dog paws, ears and
    tail and macaque hands, feet and tail articulate independently. All phase
    functions are continuous. Resources are created once; frames do no I/O.
    """
    WIDTH, HEIGHT = 1280, 720
    BACKGROUND = '#000000'

    def __init__(self, root=None):
        self.root = Path(root) if root else Path(__file__).resolve().parents[1]
        self.render_count = 0
        self.colors = {key: QColor(value) for key, value in {
            'black': '#000000', 'line': '#493125', 'fur': '#C58A54',
            'fur_light': '#E6AF73', 'fur_dark': '#915A36', 'cream': '#FFF0D4',
            'cream_shadow': '#EAD5B0', 'saddle': '#684936', 'nose': '#302521',
            'eye': '#372922', 'white': '#FFF7E9', 'skin': '#E4AB7D',
            'skin_light': '#F1C69A', 'cheek': '#CB7556', 'tongue': '#D77C74',
            'mouth': '#512F2C', 'toe': '#96633F',
        }.items()}
        self.paths = self._paths()

    @staticmethod
    def _path(start, segments, close=True):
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

    def _paths(self):
        return {
            'dog_body': self._path((-47, -302), [
                (-85, -268, -84, -184, -60, -128),
                (-34, -93, 37, -93, 65, -130),
                (84, -184, 85, -270, 49, -302),
                (18, -321, -20, -321, -47, -302)]),
            'dog_chest': self._path((-36, -298), [
                (-57, -260, -63, -202, -45, -152),
                (-20, -119, 26, -119, 45, -156),
                (63, -205, 55, -260, 34, -298),
                (10, -312, -17, -311, -36, -298)]),
            'dog_head': self._path((-75, -58), [
                (-49, -100, 45, -105, 78, -59),
                (106, -21, 104, 37, 66, 69),
                (28, 99, -34, 98, -68, 68),
                (-105, 34, -103, -19, -75, -58)]),
            'dog_ear': self._path((0, 0), [
                (-29, 0, -42, 38, -39, 80),
                (-39, 112, -20, 139, -2, 128),
                (20, 113, 20, 69, 15, 39),
                (11, 17, 9, 4, 0, 0)]),
            'dog_blaze': self._path((-14, -88), [
                (-31, -53, -16, -18, -38, 9),
                (-56, 27, -59, 48, -44, 64),
                (-19, 87, 24, 84, 47, 61),
                (62, 40, 53, 22, 34, 5),
                (12, -19, 24, -60, 11, -90),
                (1, -93, -6, -93, -14, -88)]),
            'dog_nose': self._path((-23, 20), [
                (-20, 8, 21, 8, 25, 20),
                (26, 30, 10, 43, 0, 43),
                (-11, 43, -27, 30, -23, 20)]),
            'monkey_body': self._path((-38, -311), [
                (-80, -286, -82, -215, -61, -151),
                (-45, -117, 37, -116, 59, -150),
                (82, -211, 79, -280, 38, -310),
                (14, -321, -17, -321, -38, -311)]),
            'monkey_chest': self._path((-29, -293), [
                (-53, -270, -55, -212, -39, -167),
                (-20, -142, 20, -141, 41, -171),
                (54, -213, 50, -267, 27, -293),
                (10, -301, -10, -301, -29, -293)]),
            'monkey_face': self._path((0, -48), [
                (-35, -88, -77, -60, -76, -16),
                (-75, 22, -59, 68, -26, 79),
                (-12, 88, 12, 88, 28, 79),
                (63, 65, 78, 20, 75, -18),
                (73, -64, 33, -87, 0, -48)]),
            'monkey_crown': self._path((-62, -62), [
                (-53, -81, -31, -92), (-35, -110),
                (-17, -103, -6, -91), (5, -115),
                (16, -105, 21, -91), (42, -102),
                (41, -88, 54, -73), (70, -54),
                (35, -71, -24, -75, -62, -62)]),
        }

    def _pen(self, color='line', width=3):
        return QPen(self.colors[color], width, Qt.PenStyle.SolidLine,
                    Qt.PenCapStyle.RoundCap, Qt.PenJoinStyle.RoundJoin)

    def _shape(self, painter, path, color, outline=True, width=3):
        painter.setBrush(self.colors[color])
        painter.setPen(self._pen(width=width) if outline else Qt.PenStyle.NoPen)
        painter.drawPath(path)

    def _ellipse(self, painter, box, color, outline=False, width=3):
        painter.setBrush(self.colors[color])
        painter.setPen(self._pen(width=width) if outline else Qt.PenStyle.NoPen)
        painter.drawEllipse(QRectF(*box))

    def _curve(self, painter, path, color, width, outline=False):
        painter.setBrush(Qt.BrushStyle.NoBrush)
        if outline:
            painter.setPen(self._pen('line', width+6))
            painter.drawPath(path)
        painter.setPen(self._pen(color, width))
        painter.drawPath(path)

    def _limb(self, painter, points, color, width):
        a, b, c = points
        path = QPainterPath(QPointF(*a))
        path.quadTo(b[0], b[1], c[0], c[1])
        self._curve(painter, path, color, width, outline=True)

    @staticmethod
    def _blink(t):
        # Smooth 240 ms blink every ~5 seconds; no random frame jitter.
        phase = (t + .9) % 5.1
        if phase >= .24:
            return 1.
        return .13+.87*(.5+.5*math.cos(2*math.pi*phase/.24))

    def _eyes(self, painter, t, *, monkey=False):
        blink = self._blink(t)
        spacing = 37 if monkey else 40
        y = -21 if monkey else -13
        for side in (-1, 1):
            x = side*spacing
            painter.save()
            painter.translate(x, y)
            painter.scale(1., blink)
            self._ellipse(painter, (-7, -10, 14, 21), 'eye')
            self._ellipse(painter, (-3, -7, 4, 5), 'white')
            painter.restore()
            brow = self._path((x-12, y-23), [(x-1, y-29, x+11, y-23)], close=False)
            self._curve(painter, brow, 'fur_dark', 3)

    def _mouth(self, painter, t, *, monkey=False):
        # Decorative singing stays continuous while a new file loads.
        voice = .5+.5*math.sin(2*math.pi*.82*t+.25*math.sin(t))
        opening = 5+21*voice*voice
        y = 51 if monkey else 52
        width = 26 if monkey else 30
        self._ellipse(painter, (-width/2, y-opening*.2, width, opening), 'mouth')
        tongue_opacity = max(0., min(1., (opening-7.)/10.))
        if tongue_opacity:
            painter.save()
            painter.setOpacity(tongue_opacity)
            self._ellipse(painter, (-width*.28, y+opening*.48, width*.56, opening*.27), 'tongue')
            painter.restore()
        smile = self._path((-25, y-1), [(-18, y+7, -width/2, y+2)], close=False)
        self._curve(painter, smile, 'line', 2.5)
        smile = self._path((width/2, y+2), [(19, y+7, 25, y-1)], close=False)
        self._curve(painter, smile, 'line', 2.5)

    def _dog(self, painter, t, beat):
        sway = math.sin(beat)
        tail = self._path((56, -165), [
            (117, -171, 150+15*math.sin(beat+.8), -208, 148+17*math.sin(beat+.8), -244)], close=False)
        self._curve(painter, tail, 'fur', 19, outline=True)
        tip = self._path((144+15*math.sin(beat+.8), -228), [
            (149+17*math.sin(beat+.8), -238, 148+17*math.sin(beat+.8), -244)], close=False)
        self._curve(painter, tip, 'cream', 19)
        for side in (-1, 1):
            lift = 11*(.5+.5*math.sin(beat+side*math.pi/2))
            ankle = (side*(54+8*sway), -25-lift)
            self._limb(painter, [(side*35, -139), (side*54, -83), ankle], 'fur', 35)
            self._ellipse(painter, (ankle[0]-30, ankle[1]-4, 63, 35), 'cream', True)
            for offset in (-7, 8):
                path = self._path((ankle[0]+offset, ankle[1]+17),
                                  [(ankle[0]+offset+1, ankle[1]+25)], close=False)
                self._curve(painter, path, 'cream_shadow', 2)
        self._shape(painter, self.paths['dog_body'], 'saddle')
        self._shape(painter, self.paths['dog_chest'], 'cream', outline=False)
        for side in (-1, 1):
            swing = math.sin(beat+side*1.0)
            elbow = (side*(107+10*swing), -225+28*swing)
            paw = (side*(145+10*swing), -242+50*swing)
            self._limb(painter, [(side*63, -278), elbow, paw], 'fur', 30)
            self._ellipse(painter, (paw[0]-22, paw[1]-23, 44, 46), 'cream', True)
            for offset in (-6, 6):
                line = self._path((paw[0]+offset, paw[1]-13), [(paw[0]+offset, paw[1]-4)], close=False)
                self._curve(painter, line, 'cream_shadow', 2)
        painter.save()
        painter.translate(2*math.sin(beat-.2), -397+4*math.sin(beat*2))
        painter.rotate(4*math.sin(beat-.45))
        for side in (-1, 1):
            painter.save()
            painter.translate(side*75, -54)
            painter.scale(-side, 1)
            painter.rotate(8*math.sin(beat+.5*side)-4)
            self._shape(painter, self.paths['dog_ear'], 'fur_dark')
            painter.restore()
        self._shape(painter, self.paths['dog_head'], 'fur_light')
        self._shape(painter, self.paths['dog_blaze'], 'cream', outline=False)
        self._ellipse(painter, (-63, 12, 127, 65), 'cream', outline=False)
        self._eyes(painter, t)
        self._shape(painter, self.paths['dog_nose'], 'nose', outline=False)
        self._ellipse(painter, (-11, 16, 17, 5), 'saddle')
        self._mouth(painter, t)
        painter.restore()

    def _monkey(self, painter, t, beat):
        sway = math.sin(beat)
        tail = self._path((50, -161), [
            (112, -118, 204+13*math.sin(beat+.7), -119, 210, -203),
            (211, -267, 153+9*math.sin(beat), -279, 139, -244),
            (131, -222, 150, -207, 167, -222)], close=False)
        self._curve(painter, tail, 'fur_dark', 17, outline=True)
        for side in (-1, 1):
            lift = 13*(.5+.5*math.sin(beat+side*math.pi/2))
            ankle = (side*(55+7*sway), -27-lift)
            self._limb(painter, [(side*34, -148), (side*(69-6*sway), -87), ankle], 'fur', 32)
            self._ellipse(painter, (ankle[0]-31, ankle[1]-1, 65, 30), 'skin_light', True)
            for offset in (-7, 5, 17):
                line = self._path((ankle[0]+offset, ankle[1]+16), [(ankle[0]+offset+2, ankle[1]+24)], close=False)
                self._curve(painter, line, 'toe', 2)
        self._shape(painter, self.paths['monkey_body'], 'fur')
        self._shape(painter, self.paths['monkey_chest'], 'cream_shadow', outline=False)
        for side in (-1, 1):
            swing = math.sin(beat+side*1.0)
            elbow = (side*(110+13*swing), -235+30*swing)
            hand = (side*(155+9*swing), -278+53*swing)
            self._limb(painter, [(side*57, -282), elbow, hand], 'fur', 27)
            painter.save()
            painter.translate(*hand)
            painter.rotate(side*(12+10*swing))
            self._ellipse(painter, (-21, -22, 42, 43), 'skin_light', True)
            for index, x in enumerate((-12, -4, 5, 13)):
                end_y = -34-(3 if index in (1, 2) else 0)+2*math.sin(beat+index*.6)
                finger = self._path((x, -12), [(x, -23, x+side*2, end_y)], close=False)
                self._curve(painter, finger, 'skin_light', 7)
            painter.restore()
        painter.save()
        painter.translate(3*math.sin(beat-.2), -397+3*math.sin(beat*2))
        painter.rotate(4*math.sin(beat-.4))
        for side in (-1, 1):
            self._ellipse(painter, (side*91-24, -32, 48, 61), 'fur', True)
            self._ellipse(painter, (side*91-15, -20, 30, 38), 'skin')
        self._ellipse(painter, (-91, -91, 182, 180), 'fur', True)
        self._shape(painter, self.paths['monkey_crown'], 'fur', outline=False)
        self._shape(painter, self.paths['monkey_face'], 'skin_light', outline=False)
        self._ellipse(painter, (-54, 21, 108, 65), 'skin', outline=False)
        self._eyes(painter, t, monkey=True)
        for side in (-1, 1):
            self._ellipse(painter, (side*8-3, 28, 6, 4), 'fur_dark')
        self._mouth(painter, t, monkey=True)
        painter.restore()

    def frame(self, state, species):
        self.render_count += 1
        t = state.get('animation_time_s', 0.)
        if not isinstance(t, (int, float)) or not math.isfinite(t):
            t = 0.
        t = max(0., float(t))
        beat = 2*math.pi*.38*t
        image = QImage(self.WIDTH, self.HEIGHT, QImage.Format.Format_RGB32)
        image.fill(self.colors['black'])
        painter = QPainter(image)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform)
        painter.translate(self.WIDTH/2+13*math.sin(beat), 650-5*math.sin(beat*2))
        painter.rotate(2.4*math.sin(beat))
        if species == 'beagle':
            self._dog(painter, t, beat)
        else:
            self._monkey(painter, t, beat)
        painter.end()
        return image
