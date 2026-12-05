#!/usr/bin/env python3
"""Dengo presentation assets and tokens. No robot or telemetry interfaces.

Qt imports are deliberately lazy so the planning/status helpers remain usable
without a desktop session or PySide6. See assets/dengo/SOURCES.md.
"""
from functools import lru_cache
from pathlib import Path

ASSET_DIR = Path(__file__).resolve().parents[1] / 'assets/dengo'
COLORS = {
    'cream': '#FEF7E9', 'surface': '#FFFEF4', 'red': '#CA0000',
    'ink': '#28231F', 'muted': '#817466', 'line': '#DED1BC',
    'soft': '#F3E8D4', 'red_soft': '#F8E5DD', 'yellow': '#F7A802',
    # Keep the legacy token name for callers; healthy UI accents are blue.
    'green': '#3E628C', 'healthy': '#3E628C', 'healthy_dark': '#86ADDF',
    'amber': '#99621F', 'danger': '#AF231C',
    'white': '#FFFFFF', 'floor': '#EEE3D0',
    'night': '#080A0D', 'graphite': '#171A20', 'on_dark': '#F5F2E9',
    'muted_dark': '#B0B6C0', 'line_dark': '#343A44',
}
_fonts_installed = False


def install_fonts(app):
    """Register bundled OFL Work Sans locally; never change system fonts."""
    global _fonts_installed
    from PySide6.QtGui import QFont, QFontDatabase
    if not _fonts_installed:
        for path in sorted((ASSET_DIR / 'fonts').glob('WorkSans-*.ttf')):
            QFontDatabase.addApplicationFont(str(path))
        _fonts_installed = True
    family = 'Work Sans' if 'Work Sans' in QFontDatabase.families() else 'DejaVu Sans'
    app.setFont(QFont(family, 10))
    return family


def install_combo_palette(app):
    """Keep every combo popup legible, including popups created after startup.

    Linux desktop palettes and locally styled panels can otherwise combine a
    dark popup with dark text. Scope both the palette and stylesheet to combo
    views; tables, camera widgets and other application palettes are untouched.
    The application owns the filter for its whole lifetime.
    """
    from PySide6.QtCore import QEvent, QObject
    from PySide6.QtGui import QColor, QPalette
    from PySide6.QtWidgets import QAbstractItemView, QComboBox, QStyledItemDelegate
    if getattr(app, '_dengo_combo_palette_filter', None) is not None:
        return app._dengo_combo_palette_filter

    class ComboPaletteFilter(QObject):
        def __init__(self):
            super().__init__(app)
            self.applying = False

        def apply_view(self, view):
            if self.applying:
                return
            self.applying = True
            try:
                palette = view.palette()
                for group in (QPalette.ColorGroup.Active, QPalette.ColorGroup.Inactive,
                              QPalette.ColorGroup.Disabled):
                    colors = {
                        QPalette.ColorRole.Base: COLORS['graphite'],
                        QPalette.ColorRole.Window: COLORS['graphite'],
                        QPalette.ColorRole.AlternateBase: '#22262E',
                        QPalette.ColorRole.Text: COLORS['on_dark'],
                        QPalette.ColorRole.WindowText: COLORS['on_dark'],
                        QPalette.ColorRole.Highlight: COLORS['red'],
                        QPalette.ColorRole.HighlightedText: '#FFFFFF',
                    }
                    if group == QPalette.ColorGroup.Disabled:
                        colors[QPalette.ColorRole.Text] = '#A6AAB2'
                        colors[QPalette.ColorRole.WindowText] = '#A6AAB2'
                    for role, color in colors.items():
                        palette.setColor(group, role, QColor(color))
                view.setPalette(palette)
                view.viewport().setPalette(palette)
                # The built-in menu delegate reads the closed combo's palette
                # instead of this view's Text/Highlight roles on some Linux
                # styles. A normal item-view delegate honors the popup palette
                # and item QSS. Preserve application-specific custom delegates.
                if view.itemDelegate().metaObject().className() == 'QComboMenuDelegate':
                    view.setItemDelegate(QStyledItemDelegate(view))
                if not view.property('dengoReadablePopup'):
                    view.setProperty('dengoReadablePopup', True)
                    view.setStyleSheet('''
                        QAbstractItemView { background:#171A20; color:#F5F2E9;
                            alternate-background-color:#22262E; border:1px solid #343A44;
                            selection-background-color:#CA0000; selection-color:#FFFFFF;
                            outline:0; padding:4px; }
                        QAbstractItemView::item { color:#F5F2E9; padding:7px 10px; }
                        QAbstractItemView::item:selected { background:#CA0000; color:#FFFFFF; }
                        QAbstractItemView::item:disabled { color:#A6AAB2; }
                    ''')
                # Discard geometry cached by the menu delegate; otherwise the
                # new, padded rows can overlap until the next popup opening.
                view.doItemsLayout()
            finally:
                self.applying = False

        def eventFilter(self, obj, event):
            if event.type() in (QEvent.Type.Show, QEvent.Type.Polish):
                if isinstance(obj, QComboBox):
                    self.apply_view(obj.view())
                elif isinstance(obj, QAbstractItemView):
                    parent = obj.parent()
                    while parent is not None and not isinstance(parent, QComboBox):
                        parent = parent.parent()
                    if isinstance(parent, QComboBox):
                        self.apply_view(obj)
            return False

    filter_ = ComboPaletteFilter()
    app._dengo_combo_palette_filter = filter_
    app.installEventFilter(filter_)
    for widget in app.allWidgets():
        if isinstance(widget, QComboBox):
            filter_.apply_view(widget.view())
    return filter_


def _color(value, default='ink'):
    return COLORS.get(value or default, value or COLORS[default])


@lru_cache(maxsize=32)
def _mark_bytes(color):
    return (ASSET_DIR / 'dengo-mark.svg').read_text().replace('#fff', _color(color)).encode()


def brand_pixmap(width=132, color='red'):
    """Compact 132x54 lockup: original hand-drawn mark + robot descriptor."""
    from PySide6.QtCore import Qt, QRectF
    from PySide6.QtGui import QFont, QPainter, QPixmap, QColor
    from PySide6.QtSvg import QSvgRenderer
    scale = max(32, int(width)) / 132
    pixmap = QPixmap(round(132 * scale), round(54 * scale))
    pixmap.fill(Qt.GlobalColor.transparent)
    painter = QPainter(pixmap)
    painter.setRenderHint(QPainter.RenderHint.Antialiasing)
    painter.scale(scale, scale)
    QSvgRenderer(_mark_bytes(color)).render(painter, QRectF(0, 1, 55, 52))
    painter.setPen(QColor(_color(color)))
    font = QFont('Work Sans')
    font.setPixelSize(10)
    font.setWeight(QFont.Weight.Medium)
    font.setLetterSpacing(QFont.SpacingType.AbsoluteSpacing, 1.4)
    painter.setFont(font)
    painter.drawText(QRectF(66, 11, 66, 14), Qt.AlignmentFlag.AlignLeft, 'ROBOT')
    painter.drawText(QRectF(66, 28, 66, 14), Qt.AlignmentFlag.AlignLeft, 'STUDIO')
    painter.end()
    return pixmap


# Original 24px outline icons, drawn for this desktop application.
_ICONS = {
    'camera': '<rect x="3" y="6" width="18" height="14" rx="3"/><path d="m8 6 2-3h4l2 3"/><circle cx="12" cy="13" r="4"/>',
    'route': '<circle cx="5" cy="5" r="2"/><circle cx="19" cy="19" r="2"/><path d="M7 5h9a4 4 0 0 1 0 8H8a3 3 0 0 0 0 6h9"/>',
    'robot': '<rect x="5" y="7" width="14" height="12" rx="4"/><path d="M12 3v4M2 11v4m20-4v4M9 16h6"/><circle cx="9" cy="11" r=".6"/><circle cx="15" cy="11" r=".6"/>',
    'activity': '<path d="M2 12h4l3-8 5 16 3-8h5"/>',
    'play': '<path d="m8 4 12 8-12 8z"/>',
    'pause': '<path d="M8 5v14m8-14v14"/>',
    'stop': '<path d="m8 2-6 6v8l6 6h8l6-6V8l-6-6z"/><rect x="9" y="9" width="6" height="6" rx=".5"/>',
    'expand': '<path d="M9 3H3v6m12-6h6v6M3 15v6h6m12-6v6h-6"/>',
    'collapse': '<path d="M3 9h6V3m6 0v6h6M9 21v-6H3m12 6v-6h6"/>',
    'radar': '<circle cx="12" cy="12" r="9"/><circle cx="12" cy="12" r="5"/><path d="m12 12 7-7"/><circle cx="12" cy="12" r="1"/>',
    'spark': '<path d="m12 2 2.5 7.5L22 12l-7.5 2.5L12 22l-2.5-7.5L2 12l7.5-2.5z"/>',
    'reset': '<path d="M3 10a9 9 0 1 1 1 7M3 4v6h6"/>',
    'plus': '<path d="M12 4v16M4 12h16"/>',
    'minus': '<path d="M4 12h16"/>',
    'arrow-right': '<path d="M3 12h18m-7-7 7 7-7 7"/>',
    'arrow-left': '<path d="M21 12H3m7-7-7 7 7 7"/>',
    'save': '<path d="M4 3h13l4 4v14H3V3h1m3 0v6h10V3M7 21v-8h10v8"/>',
    'hand': '<path d="M8 12V5a2 2 0 0 1 4 0v6-7a2 2 0 0 1 4 0v8-5a2 2 0 0 1 4 0v8c0 5-3 7-7 7-3 0-4-2-6-4l-3-4a2 2 0 0 1 3-2l1 1"/>',
    'thermo': '<path d="M10 14V5a3 3 0 0 1 6 0v9a5 5 0 1 1-6 0"/><path d="M13 8v9m6-10h2m-2 4h2"/>',
    'eye': '<path d="M2 12c5-9 15-9 20 0-5 9-15 9-20 0z"/><circle cx="12" cy="12" r="3"/>',
    'close': '<path d="m6 6 12 12M18 6 6 18"/>',
    'check': '<path d="m4 12 5 5L20 6"/>',
    'settings': '<path d="M4 7h16M4 17h16"/><circle cx="9" cy="7" r="3"/><circle cx="16" cy="17" r="3"/>',
    'info': '<circle cx="12" cy="12" r="9"/><path d="M12 11v6m0-10v.1"/>',
    'map': '<path d="m3 5 6-2 6 2 6-2v16l-6 2-6-2-6 2zm6-2v16m6-14v16"/>',
    'home': '<path d="m2 11 10-9 10 9M5 9v12h5v-7h4v7h5V9"/>',
}


def icon(name, size=20, color=None):
    from PySide6.QtCore import Qt, QRectF
    from PySide6.QtGui import QIcon, QPainter, QPixmap
    from PySide6.QtSvg import QSvgRenderer
    aliases = {'fullscreen': 'expand', 'screen': 'expand', 'refresh': 'reset',
               'motion': 'activity', 'navigation': 'route', 'sparkles': 'spark',
               'arrow_right': 'arrow-right', 'arrow_left': 'arrow-left'}
    name = aliases.get(name, name)
    if name == 'dengo':
        raw = _mark_bytes(color or 'red')
    else:
        body = _ICONS.get(name, _ICONS['info'])
        raw = (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24" '
               f'fill="none" stroke="{_color(color)}" stroke-width="1.6" '
               f'stroke-linecap="round" stroke-linejoin="round">{body}</svg>').encode()
    pixmap = QPixmap(int(size), int(size))
    pixmap.fill(Qt.GlobalColor.transparent)
    painter = QPainter(pixmap)
    QSvgRenderer(raw).render(painter, QRectF(0, 0, size, size))
    painter.end()
    return QIcon(pixmap)


def apply_scene_theme(model, mujoco):
    """Only change the loaded scene's sky/floor render colors, never physics."""
    import numpy as np
    sky = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_TEXTURE, 'studio_sky')
    if sky >= 0:
        channels = int(model.tex_nchannel[sky])
        start = int(model.tex_adr[sky])
        pixels = int(model.tex_width[sky]) * int(model.tex_height[sky])
        texture = model.tex_data[start:start + pixels * channels].reshape(pixels, channels)
        texture[:, :3] = np.array([8, 10, 13], np.uint8)
    floor = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, 'display_floor')
    if floor >= 0:
        model.geom_rgba[floor] = [.075, .085, .10, 1.]
