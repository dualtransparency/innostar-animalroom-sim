#!/usr/bin/env python3
"""Dengo's animal-room UI components; emit intentions, never control hardware.

The host owns loading, planning, simulation and result storage. This module has
no service, device, ROS, network or motion-IPC dependencies. Methods beginning
with set_ are signal-silent except for normal widget repaint/layout events.
"""
import math
from pathlib import Path

from PySide6.QtCore import Qt, Signal, QSize, QRectF, QPointF
from PySide6.QtGui import QColor, QPainter, QPainterPath, QPen, QPolygonF, QPixmap
from PySide6.QtWidgets import (QWidget, QFrame, QLabel, QComboBox, QPushButton,
                               QVBoxLayout, QHBoxLayout, QGridLayout,
                               QProgressBar, QSizePolicy, QListWidget, QListWidgetItem, QLayout)

from dengo_theme import COLORS, icon


SCENES = (('studio', 'Dengo Studio'), ('lab', 'Laboratory validation'), ('monkey', 'Monkey facility'),
          ('dog', 'Beagle facility'))
ACTIVE_STATES = frozenset(('running', 'previewing', 'navigating', 'turning',
                          'opening_doors', 'closing_doors', 'aiming', 'settling',
                          'observing', 'gesturing', 'door_open', 'door_close'))
TERMINAL_STATES = frozenset(('completed', 'stopped', 'cancelled', 'failed', 'error'))


def _finite(value):
    return isinstance(value, (float, int)) and not isinstance(value, bool) and math.isfinite(value)


def _label(text='', name=None):
    item = QLabel(text)
    item.setTextFormat(Qt.TextFormat.PlainText)
    item.setWordWrap(True)
    item.setMinimumWidth(0)
    item.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
    if name:
        item.setObjectName(name)
    return item


def _target_title(target):
    compartment = str(target.get('compartment_id') or target.get('id') or '')
    tokens = compartment.split('-')
    tier = 'Upper' if 'U' in tokens else 'Lower' if 'D' in tokens else 'Observation'
    return f'{compartment} · {tier}'


class FacilityPanel(QFrame):
    """Compact simulation operator panel, suitable for a 360–420 px sidebar.

    ``set_plan`` accepts summary keys ``title``, ``path_length_m`` (or
    ``distance_m``), ``duration_s`` (or ``nominal_duration_s``), ``eligible`` and
    ``warnings``. ``set_status`` accepts state/phase, stage, elapsed_s,
    duration_s, progress (0..1), message and result_path. Unknown fields are
    ignored so the panel does not become a second mission-schema validator.

    The buttons emit signals only. A target change revokes local readiness and
    emits selection_changed; the host should invalidate its old plan as well.
    """
    scene_requested = Signal(str)
    selection_changed = Signal(str)
    plan_requested = Signal(str)
    preview_requested = Signal()
    run_requested = Signal()
    pause_requested = Signal()
    stop_requested = Signal()
    reset_requested = Signal()
    plan_patrol_requested = Signal(object)
    skip_requested = Signal()
    save_mission_requested = Signal()
    load_mission_requested = Signal()
    restore_mission_requested = Signal()
    obstacle_requested = Signal(object)
    clear_obstacles_requested = Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName('facilityPanel')
        self.setMinimumWidth(0)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Minimum)
        self.setStyleSheet('''
            QFrame#facilityPanel { background:#FFFEF4; border:1px solid #DFD1BE; border-radius:15px; }
            QFrame#facilityPanel QLabel { color:#28231F; border:0; background:transparent; }
            QFrame#facilityPanel QLabel#facilityEyebrow { color:#CA0000; font-size:10px; font-weight:600; }
            QFrame#facilityPanel QLabel#facilityTitle { font-size:17px; font-weight:600; }
            QFrame#facilityPanel QLabel#facilitySubtle { color:#817466; font-size:11px; }
            QFrame#facilityPanel QLabel#facilityBadge { color:#99621F; background:#F3E8D4; padding:5px 8px; border-radius:5px; font-size:10px; }
            QFrame#facilityPanel QLabel#facilityError { color:#AF231C; font-size:11px; }
            QFrame#facilityPanel QComboBox { min-height:26px; background:#FEF7E9; border:1px solid #DED1BC; border-radius:7px; padding:4px 7px; }
            QFrame#facilityPanel QPushButton { min-height:28px; padding:7px 8px; border:1px solid #DED1BC; border-radius:9px; background:#FFFEF4; color:#28231F; }
            QFrame#facilityPanel QPushButton:hover { background:#F3E8D4; }
            QFrame#facilityPanel QPushButton#facilityPlan { background:#CA0000; border-color:#CA0000; color:#FFFEF4; }
            QFrame#facilityPanel QPushButton#facilityRun { background:#28231F; border-color:#28231F; color:#FFFEF4; }
            QFrame#facilityPanel QPushButton#facilityStop { color:#AF231C; border-color:#AF231C; }
            QFrame#facilityPanel QPushButton:disabled { color:#A59687; background:#F4EDE1; border-color:#E3D8C8; }
            QFrame#facilityPanel QPushButton#facilityPlan:disabled,
            QFrame#facilityPanel QPushButton#facilityRun:disabled,
            QFrame#facilityPanel QPushButton#facilityStop:disabled { color:#A59687; background:#F4EDE1; border-color:#E3D8C8; }
            QFrame#facilityPanel QProgressBar { border:0; background:#EDE0CB; max-height:5px; border-radius:2px; }
            QFrame#facilityPanel QProgressBar::chunk { background:#CA0000; }
        ''')
        self._scene_name = 'studio'
        self._scene = {}
        self._targets = []
        self._loading = False
        self._plan_ready = False
        self._state = 'idle'
        self._running = False
        self._plan = None
        self._queue = []
        self._queue_status = {}
        self._controls_key = None
        layout = QVBoxLayout(self)
        # The host appends advanced controls after construction. Propagate the
        # resulting minimum height to QScrollArea rather than compressing the
        # details subtree to the viewport's remaining height.
        layout.setSizeConstraint(QLayout.SizeConstraint.SetMinimumSize)
        layout.setContentsMargins(12, 12, 12, 12)
        layout.setSpacing(8)
        layout.setAlignment(Qt.AlignmentFlag.AlignTop)
        layout.addWidget(_label('ENVIRONMENTS / INSPECTION', 'facilityEyebrow'))
        layout.addWidget(_label('Facility Mission Planner', 'facilityTitle'))
        self.scene_combo = QComboBox()
        self.scene_combo.setObjectName('facilityScene')
        self.scene_combo.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.scene_combo.setMinimumContentsLength(12)
        for key, title in SCENES:
            self.scene_combo.addItem(title, key)
        self.scene_combo.currentIndexChanged.connect(self._request_scene)
        layout.addWidget(self.scene_combo)
        self.loading_label = _label('', 'facilitySubtle')
        self.loading_label.hide()
        layout.addWidget(self.loading_label)

        self.studio_note = _label('Choose a facility to plan a simulated cage inspection.', 'facilitySubtle')
        layout.addWidget(self.studio_note)
        self.details = QWidget()
        self.details.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Minimum)
        detail = QVBoxLayout(self.details)
        detail.setSizeConstraint(QLayout.SizeConstraint.SetMinimumSize)
        detail.setContentsMargins(0, 0, 0, 0)
        detail.setSpacing(8)
        self.badge = _label('SIMULATION · NO ROBOT OUTPUT', 'facilityBadge')
        detail.addWidget(self.badge)
        selector_grid = QGridLayout()
        selector_grid.setColumnMinimumWidth(0, 44)
        selector_grid.setColumnStretch(1, 1)
        self.selector_labels = []
        for row, title in enumerate(('Room', 'Cage')):
            caption = _label(title, 'facilitySubtle')
            caption.setFixedWidth(44)
            caption.setWordWrap(False)
            caption.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Preferred)
            self.selector_labels.append(caption)
            selector_grid.addWidget(caption, row, 0)
        self.room_combo = QComboBox()
        self.room_combo.setObjectName('facilityRoom')
        self.target_combo = QComboBox()
        self.target_combo.setObjectName('facilityTarget')
        for combo in (self.room_combo, self.target_combo):
            combo.setMinimumContentsLength(9)
            combo.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
            combo.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        selector_grid.addWidget(self.room_combo, 0, 1)
        selector_grid.addWidget(self.target_combo, 1, 1)
        detail.addLayout(selector_grid)
        self.room_combo.currentIndexChanged.connect(self._room_changed)
        self.target_combo.currentIndexChanged.connect(self._selection_changed)
        self.target_note = _label('', 'facilitySubtle')
        detail.addWidget(self.target_note)
        self.plan_summary = _label('Choose a cage, then plan its route.', 'facilitySubtle')
        detail.addWidget(self.plan_summary)
        self.plan_button = self._button('Plan route', 'route', self._request_plan, 'facilityPlan')
        detail.addWidget(self.plan_button)
        row = QHBoxLayout()
        self.preview_button = self._button('Preview', 'eye', self.preview_requested.emit)
        self.run_button = self._button('Run simulation', 'play', self.run_requested.emit, 'facilityRun')
        row.addWidget(self.preview_button, 1)
        row.addWidget(self.run_button, 1)
        detail.addLayout(row)
        row = QHBoxLayout()
        self.pause_button = self._button('Pause', 'pause', self.pause_requested.emit)
        self.stop_button = self._button('Stop', 'stop', self.stop_requested.emit, 'facilityStop')
        self.reset_button = self._button('Reset', 'reset', self.reset_requested.emit)
        for item in (self.pause_button, self.stop_button, self.reset_button):
            row.addWidget(item, 1)
        detail.addLayout(row)
        self.progress = QProgressBar()
        self.progress.setRange(0, 1000)
        self.progress.setValue(0)
        self.progress.setTextVisible(False)
        detail.addWidget(self.progress)
        self.status_label = _label('No simulation running.', 'facilitySubtle')
        detail.addWidget(self.status_label)
        self.result_label = _label('', 'facilitySubtle')
        self.result_label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.result_label.hide()
        detail.addWidget(self.result_label)
        self.queue_header = self._button('Mission queue · 0 cages', 'route', self._toggle_queue)
        self.queue_header.setCheckable(True)
        detail.addWidget(self.queue_header)
        self.queue_body = QWidget()
        self.queue_body.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Minimum)
        queue_layout = QVBoxLayout(self.queue_body)
        queue_layout.setSizeConstraint(QLayout.SizeConstraint.SetMinimumSize)
        queue_layout.setContentsMargins(0, 0, 0, 0)
        queue_layout.setSpacing(6)
        self.queue_note = _label('Ordered upper-tier candidates · simulation only', 'facilitySubtle')
        queue_layout.addWidget(self.queue_note)
        row = QHBoxLayout()
        self.add_cage_button = self._button('Add cage', 'plus', self._add_cage)
        self.add_room_button = self._button('Add room', 'plus', self._add_room)
        row.addWidget(self.add_cage_button)
        row.addWidget(self.add_room_button)
        queue_layout.addLayout(row)
        self.queue_list = QListWidget()
        self.queue_list.setMinimumWidth(0)
        self.queue_list.setFixedHeight(108)
        self.queue_list.setStyleSheet('QListWidget { background:#FEF7E9; border:1px solid #DED1BC; border-radius:7px; font-size:11px; }')
        self.queue_list.currentRowChanged.connect(lambda *_: self._refresh_controls())
        queue_layout.addWidget(self.queue_list)
        row = QHBoxLayout()
        self.remove_cage_button = self._button('Remove', 'close', self._remove_cage)
        self.clear_queue_button = self._button('Clear queue', 'reset', self._clear_queue)
        row.addWidget(self.remove_cage_button)
        row.addWidget(self.clear_queue_button)
        queue_layout.addLayout(row)
        self.plan_patrol_button = self._button('Plan queued patrol', 'route', self._request_patrol, 'facilityPlan')
        queue_layout.addWidget(self.plan_patrol_button)
        row = QHBoxLayout()
        self.save_mission_button = self._button('Save mission', 'save', self.save_mission_requested.emit)
        self.load_mission_button = self._button('Load mission', 'arrow-right', self.load_mission_requested.emit)
        row.addWidget(self.save_mission_button)
        row.addWidget(self.load_mission_button)
        queue_layout.addLayout(row)
        self.restore_mission_button = self._button('Restore checkpoint', 'reset', self.restore_mission_requested.emit)
        queue_layout.addWidget(self.restore_mission_button)
        detail.addWidget(self.queue_body)
        self.queue_body.hide()
        row = QHBoxLayout()
        self.skip_button = self._button('Skip cage', 'arrow-right', self.skip_requested.emit)
        self.obstacle_button = self._button('Add obstacle ahead', 'plus',
                                             lambda: self.obstacle_requested.emit({'kind': 'ahead'}))
        row.addWidget(self.skip_button)
        row.addWidget(self.obstacle_button)
        detail.addLayout(row)
        self.clear_obstacles_button = self._button('Clear simulated obstacles', 'reset', self.clear_obstacles_requested.emit)
        detail.addWidget(self.clear_obstacles_button)
        self.real_note = _label('Kinematic preview. Real facility execution is not enabled.', 'facilitySubtle')
        detail.addWidget(self.real_note)
        self.error_label = _label('', 'facilityError')
        self.error_label.hide()
        layout.addWidget(self.details)
        layout.addWidget(self.error_label)
        self.details.hide()
        self._refresh_controls()

    def _button(self, title, symbol, callback, name=None):
        item = QPushButton(title)
        if name:
            item.setObjectName(name)
        color = 'surface' if name in ('facilityPlan', 'facilityRun') else 'red' if name == 'facilityStop' else 'ink'
        item.setIcon(icon(symbol, 16, color))
        item.setIconSize(QSize(16, 16))
        item.setMinimumHeight(44)
        item.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        item.clicked.connect(callback)
        return item

    def _request_scene(self):
        name = self.scene_combo.currentData()
        if name:
            self.scene_requested.emit(name)

    def _request_plan(self):
        target = self.selected_target_id()
        if (target or self._scene_name == 'lab') and not self._loading:
            self.plan_requested.emit(target)

    def selected_target_id(self):
        return str(self.target_combo.currentData() or '')

    def queued_target_ids(self):
        """Return an independent, ordered list of semantic target IDs."""
        return list(self._queue)

    def set_queue(self, target_ids):
        """Restore a queue without emitting selection or planning signals."""
        if not isinstance(target_ids, (list, tuple)):
            raise ValueError('Mission queue must contain target IDs')
        allowed = {t['id'] for t in self._targets if self._upper_target(t)}
        if any(not isinstance(key, str) or key not in allowed for key in target_ids):
            raise ValueError('Queue contains an unknown or non-upper-tier target')
        self._queue = list(dict.fromkeys(target_ids))
        self._queue_status = {}
        self._refresh_queue()

    @staticmethod
    def _upper_target(target):
        return 'U' in str(target.get('compartment_id') or target.get('id') or '').split('-')

    def _toggle_queue(self):
        self.queue_body.setVisible(self.queue_header.isChecked())

    def _refresh_queue(self):
        selected = self.queue_list.currentRow()
        self.queue_list.blockSignals(True)
        self.queue_list.clear()
        done = set(self._queue_status.get('completed_target_ids', []))
        skipped = set(self._queue_status.get('skipped_target_ids', []))
        current = self._queue_status.get('current_target_id', self._queue_status.get('target_id'))
        for index, key in enumerate(self._queue):
            marker = '✓' if key in done else '–' if key in skipped else '→' if key == current else '·'
            item = QListWidgetItem(f'{index+1:02d} {marker} {key}')
            item.setData(Qt.ItemDataRole.UserRole, key)
            item.setToolTip(key)
            self.queue_list.addItem(item)
        if self._queue:
            self.queue_list.setCurrentRow(max(0, min(selected, len(self._queue)-1)))
        self.queue_list.blockSignals(False)
        self.queue_header.setText('Mission files' if self._scene_name == 'lab' else
                                  f'Mission queue · {len(self._queue)} cages')
        self._refresh_controls()

    @staticmethod
    def _queue_progress_key(status):
        return (tuple(status.get('completed_target_ids', [])),
                tuple(status.get('skipped_target_ids', [])),
                status.get('current_target_id', status.get('target_id')))

    def _queue_edited(self):
        self._queue_status = {}
        self._refresh_queue()
        self._selection_changed()

    def _add_cage(self):
        target = next((t for t in self._targets if t['id'] == self.selected_target_id()), None)
        if target and self._upper_target(target) and target['id'] not in self._queue:
            self._queue.append(target['id'])
            self._queue_edited()

    def _add_room(self):
        additions = [t['id'] for t in self._targets
                     if str(t.get('room_id', '')) == self.room_combo.currentData()
                     and self._upper_target(t) and t['id'] not in self._queue]
        if additions:
            self._queue.extend(additions)
            self._queue_edited()

    def _remove_cage(self):
        index = self.queue_list.currentRow()
        if 0 <= index < len(self._queue):
            self._queue.pop(index)
            self._queue_edited()

    def _clear_queue(self):
        if self._queue:
            self._queue.clear()
            self._queue_edited()

    def _request_patrol(self):
        if self._queue and not self._loading:
            self.plan_patrol_requested.emit(self.queued_target_ids())

    @property
    def scene_name(self):
        return self._scene_name

    def set_scene(self, name, scene_dict=None):
        """Set the successfully loaded scene, without emitting any intention."""
        if name not in dict(SCENES):
            raise ValueError('Unknown facility scene')
        self._scene_name = name
        self._scene = scene_dict if isinstance(scene_dict, dict) else {}
        self._targets = [t for t in self._scene.get('inspection_targets', [])
                         if isinstance(t, dict) and isinstance(t.get('id'), str) and t['id']]
        self.scene_combo.blockSignals(True)
        self.scene_combo.setCurrentIndex(self.scene_combo.findData(name))
        self.scene_combo.blockSignals(False)
        self.room_combo.blockSignals(True)
        self.room_combo.clear()
        rooms = list(dict.fromkeys(str(t.get('room_id', '')) for t in self._targets))
        for room in rooms:
            self.room_combo.addItem(room or 'Unspecified', room)
        self.room_combo.blockSignals(False)
        self._fill_targets()
        self._state = 'idle'
        self._running = False
        self._plan_ready = False
        self._plan = None
        self.set_queue([])
        laboratory = name == 'lab'
        self.plan_button.setText('Build lab workflow' if laboratory else 'Plan route')
        self.plan_summary.setText('Build the upper/lower equipment workflow and return to the doorway.'
                                 if laboratory else 'Choose a cage, then plan its route.')
        for widget in (*self.selector_labels, self.room_combo, self.target_combo,
                       self.queue_note, self.add_cage_button, self.add_room_button,
                       self.queue_list, self.remove_cage_button, self.clear_queue_button,
                       self.plan_patrol_button, self.restore_mission_button, self.skip_button):
            widget.setVisible(not laboratory)
        if laboratory:
            self.target_note.setText('Equipment shelves · no animal inference. Room dimensions are an editable template.')
        self.status_label.setText('No simulation running.')
        self.progress.setValue(0)
        self.result_label.hide()
        self.error_label.hide()
        self.details.setVisible(name != 'studio')
        self.studio_note.setVisible(name == 'studio')
        self.set_loading(False)

    def _fill_targets(self):
        room = self.room_combo.currentData()
        targets = [t for t in self._targets if str(t.get('room_id', '')) == room]
        self.target_combo.blockSignals(True)
        self.target_combo.clear()
        for target in targets:
            self.target_combo.addItem(_target_title(target), target['id'])
        # The upper tier is the initial candidate for the current fixed camera;
        # actual feasibility belongs to the planner, never to this selection.
        upper = next((i for i, t in enumerate(targets)
                      if 'U' in str(t.get('compartment_id', '')).split('-')), 0)
        if targets:
            self.target_combo.setCurrentIndex(upper)
        self.target_combo.blockSignals(False)
        self._refresh_target_note()

    def _room_changed(self):
        self._fill_targets()
        self._selection_changed()

    def _refresh_target_note(self):
        target = next((t for t in self._targets if t['id'] == self.selected_target_id()), None)
        if target is None:
            self.target_note.setText('No observation targets in this room.')
            return
        pos = target.get('position', [])
        height = f' · target height {pos[2]:.2f} m' if len(pos) >= 3 and _finite(pos[2]) else ''
        self.target_note.setText('Map-fixed observation'+height)
        self.target_note.setToolTip(target['id'])

    def _selection_changed(self):
        self._refresh_target_note()
        self._plan_ready = False
        self._plan = None
        self.plan_summary.setText('Selection changed. Plan a new route.')
        self.error_label.hide()
        self.result_label.hide()
        self.progress.setValue(0)
        self._state = 'idle'
        self._running = False
        self._refresh_controls()
        self.selection_changed.emit(self.selected_target_id())

    def set_loading(self, loading, message=''):
        self._loading = bool(loading)
        self.loading_label.setVisible(self._loading or bool(message))
        self.loading_label.setText(message or ('Loading facility…' if self._loading else ''))
        self._refresh_controls()

    def set_plan(self, summary):
        summary = summary if isinstance(summary, dict) else {}
        self._plan = summary or None
        self._plan_ready = bool(summary) and summary.get('eligible') is not False
        self._state = 'ready' if self._plan_ready else 'idle'
        self._running = False
        title = str(summary.get('title') or 'Cage inspection')
        path = summary.get('path_length_m', summary.get('distance_m'))
        duration = summary.get('duration_s', summary.get('nominal_duration_s'))
        parts = []
        if _finite(path):
            parts.append(f'{path:.1f} m route')
        if _finite(duration):
            parts.append(f'{duration:.0f} s simulation')
        self.plan_summary.setText(title + ('\n'+' · '.join(parts) if parts else ''))
        warnings = summary.get('warnings', [])
        if isinstance(warnings, str):
            warnings = [warnings]
        self.plan_summary.setToolTip('\n'.join(str(x) for x in warnings))
        self.status_label.setText('Ready for local preview or simulation.' if self._plan_ready
                                  else 'No runnable simulation plan.')
        self.progress.setValue(0)
        self.result_label.hide()
        self.error_label.hide()
        self._refresh_controls()

    def set_status(self, status):
        status = status if isinstance(status, dict) else {}
        state = str(status.get('state') or status.get('phase') or 'idle')
        if status.get('paused') is True:
            state = 'paused'
        if status.get('complete') is True:
            state = 'completed'
        self._state = state
        self._running = status.get('running') is True and state not in TERMINAL_STATES and state != 'paused'
        stage = str(status.get('stage') or state).replace('_', ' ').capitalize()
        if state == 'completed':
            stage = 'Inspection complete'
        elif state == 'stopped':
            stage = 'Simulation stopped'
        elif state == 'paused':
            stage = 'Paused · '+stage
        elif state == 'blocked':
            stage = 'Route blocked · waiting for a local alternative'
        elapsed = status.get('elapsed_s', status.get('elapsed_sim_s'))
        duration = status.get('duration_s', status.get('nominal_duration_s'))
        progress = status.get('progress', status.get('progress_fraction'))
        if not _finite(progress) and _finite(elapsed) and _finite(duration) and duration > 0:
            progress = elapsed/duration
        if state == 'completed':
            progress = 1.
        if _finite(progress):
            self.progress.setValue(round(1000*min(1., max(0., progress))))
        parts = [stage]
        if _finite(elapsed):
            parts.append(f'{elapsed:.1f} s simulated')
        total, completed = status.get('total_targets'), status.get('completed_count')
        if _finite(total) and _finite(completed):
            noun = 'checkpoints' if self._scene_name == 'lab' else 'cages'
            parts.append(f'{int(completed)}/{int(total)} {noun} complete')
            skipped = status.get('skipped_count')
            if _finite(skipped) and skipped > 0:
                parts.append(f'{int(skipped)} skipped')
        message = status.get('blocked_reason') or status.get('message')
        text = ' · '.join(parts)
        if message:
            text += '\n'+str(message)
        self.status_label.setText(text)
        if any(key in status for key in ('completed_target_ids', 'skipped_target_ids', 'current_target_id', 'target_id')):
            changed = self._queue_progress_key(status) != self._queue_progress_key(self._queue_status)
            self._queue_status = status
            if changed:
                self._refresh_queue()
        result_path = status.get('result_path') or status.get('saved_path')
        if result_path:
            self.result_label.setText('Saved: '+Path(str(result_path)).name)
            self.result_label.setToolTip(str(result_path))
            self.result_label.show()
        self._refresh_controls()

    def set_error(self, message):
        self._loading = False
        self.loading_label.hide()
        self._plan_ready = False
        self._state = 'error'
        self._running = False
        self.scene_combo.blockSignals(True)
        self.scene_combo.setCurrentIndex(self.scene_combo.findData(self._scene_name))
        self.scene_combo.blockSignals(False)
        self.error_label.setText(str(message))
        self.error_label.setToolTip(str(message))
        self.error_label.setVisible(bool(message))
        self._refresh_controls()

    def _refresh_controls(self):
        key = (self._running, self._state, self._scene_name, self._loading, self._plan_ready,
               self.selected_target_id(), self.room_combo.currentData(), bool(self._queue),
               self.queue_list.currentRow(), bool(self._plan))
        if key == self._controls_key:
            return
        self._controls_key = key
        active = self._running or self._state in ACTIVE_STATES
        paused = self._state == 'paused'
        blocked = self._state == 'blocked'
        busy = active or paused or blocked
        facility = self._scene_name != 'studio'
        # Scene switches are blocked during a run/loading, then become usable
        # again after errors; this is UI state, not a robot-command permission.
        self.scene_combo.setEnabled(not self._loading and not busy)
        can_select = facility and not self._loading and not busy
        self.room_combo.setEnabled(can_select)
        self.target_combo.setEnabled(can_select)
        self.plan_button.setEnabled(can_select and (bool(self.selected_target_id()) or self._scene_name == 'lab'))
        playable = facility and self._plan_ready and not self._loading and not busy
        self.preview_button.setEnabled(playable)
        self.run_button.setEnabled(playable)
        self.pause_button.setEnabled(facility and busy and not self._loading)
        self.pause_button.setText('Resume' if paused or blocked else 'Pause')
        self.pause_button.setIcon(icon('play' if paused or blocked else 'pause', 16, 'ink'))
        self.stop_button.setEnabled(facility and busy and not self._loading)
        self.reset_button.setEnabled(facility and not self._loading and not active and not blocked)
        target = next((t for t in self._targets if t['id'] == self.selected_target_id()), {})
        self.add_cage_button.setEnabled(can_select and self._upper_target(target))
        self.add_room_button.setEnabled(can_select and any(
            str(t.get('room_id', '')) == self.room_combo.currentData() and self._upper_target(t)
            for t in self._targets))
        self.queue_list.setEnabled(can_select)
        self.remove_cage_button.setEnabled(can_select and self.queue_list.currentRow() >= 0)
        self.clear_queue_button.setEnabled(can_select and bool(self._queue))
        self.plan_patrol_button.setEnabled(can_select and bool(self._queue))
        self.save_mission_button.setEnabled(facility and not self._loading and bool(self._queue or self._plan))
        self.load_mission_button.setEnabled(can_select)
        self.restore_mission_button.setEnabled(can_select)
        self.skip_button.setEnabled(facility and busy and not self._loading and bool(self._queue))
        self.obstacle_button.setEnabled(facility and not self._loading)
        self.clear_obstacles_button.setEnabled(facility and not self._loading)


class FacilityMap(QWidget):
    """Read-only floorplan overlay with route, goal and simulated robot pose.

    Coordinates remain the facility's fixed metre frame. Pointer-anchored wheel
    zoom and dragging only alter the view; no waypoint or motion signal exists.
    """
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(180, 130)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self._scene = {}
        self._route = []
        self._pose = None
        self._target = None
        self._zoom = 1.
        self._pan = [0., 0.]
        self._last = None
        self._transform = (0., 0., 1.)
        self._view_bounds = None
        self._manual_view = False
        self._default_focus_pending = True
        self._obstacles = []
        self._progress = {}
        self._static_layer = None
        self._static_key = None
        self._static_build_count = 0
        self.setCursor(Qt.CursorShape.OpenHandCursor)
        self.setToolTip('Drag to pan · Scroll to zoom at the pointer · Route fits the planned path')

    def set_scene(self, scene):
        self._scene = scene if isinstance(scene, dict) else {}
        self._route = []
        self._pose = self._target = None
        self._obstacles = []
        self._progress = {}
        self._static_layer = None
        self._static_key = None
        self.fit_view()
        self._manual_view = False
        self._default_focus_pending = True
        spawn = self._scene.get('robot_spawn', [])
        if (isinstance(spawn, (list, tuple)) and len(spawn) >= 2
                and all(_finite(v) for v in spawn[:2])):
            self._view_bounds = self._local_bounds(*spawn[:2])
            self._default_focus_pending = False

    def set_obstacles(self, obstacles):
        """Display supplied simulated circular obstacles in fixed map metres."""
        clean = []
        for obstacle in obstacles if isinstance(obstacles, (list, tuple)) else []:
            if not isinstance(obstacle, dict):
                continue
            x, y, radius = obstacle.get('x'), obstacle.get('y'), obstacle.get('radius_m')
            if all(_finite(v) for v in (x, y, radius)) and radius > 0:
                clean.append({'x': float(x), 'y': float(y), 'radius_m': float(radius)})
        if clean != self._obstacles:
            self._obstacles = clean
            self.update()

    def set_progress(self, status):
        """Display completed/current target markers; never alter their coordinates."""
        status = status if isinstance(status, dict) else {}
        progress = {'completed_target_ids': list(status.get('completed_target_ids', [])),
                    'current_target_id': status.get('current_target_id', status.get('target_id'))}
        if progress != self._progress:
            self._progress = progress
            self.update()

    def set_route(self, points):
        route = [tuple(float(v) for v in p[:2]) for p in points
                       if isinstance(p, (list, tuple)) and len(p) >= 2
                       and all(_finite(v) for v in p[:2])]
        if route != self._route:
            self._route = route
            if not self._manual_view:
                self.fit_route()
            else:
                self.update()

    def set_pose(self, pose):
        if isinstance(pose, dict):
            pose = [pose.get('x_m'), pose.get('y_m'), pose.get('yaw_rad')]
        pose = tuple(pose[:3]) if isinstance(pose, (list, tuple)) and len(pose) >= 3 and all(_finite(v) for v in pose[:3]) else None
        if pose != self._pose:
            self._pose = pose
            if pose is not None and self._default_focus_pending and not self._route and not self._manual_view:
                self._view_bounds = self._local_bounds(*pose[:2])
                self._default_focus_pending = False
            self.update()

    def set_target(self, point):
        target = tuple(point[:2]) if isinstance(point, (list, tuple)) and len(point) >= 2 and all(_finite(v) for v in point[:2]) else None
        if target != self._target:
            self._target = target
            self.update()

    def fit_view(self):
        """Fit the complete facility, preserving all map coordinates."""
        self._view_bounds = None
        self._manual_view = True
        self._default_focus_pending = False
        self._zoom = 1.
        self._pan[:] = [0., 0.]
        self.update()

    def fit_route(self):
        """Fit the current fixed-map path/target with two metres of context."""
        points = list(self._route)
        if self._target is not None:
            points.append(self._target)
        if not points:
            self.fit_view()
            self._manual_view = False
            return
        xs, ys = zip(*points)
        self._view_bounds = (min(xs)-2., min(ys)-2., max(xs)+2., max(ys)+2.)
        self._manual_view = False
        self._default_focus_pending = False
        self._zoom = 1.
        self._pan[:] = [0., 0.]
        self.update()

    def focus_current(self):
        """Show the robot's room, or its local corridor if outside a room."""
        if self._pose is None:
            self.fit_route()
            return
        self._view_bounds = self._local_bounds(*self._pose[:2])
        self._manual_view = True
        self._default_focus_pending = False
        self._zoom = 1.
        self._pan[:] = [0., 0.]
        self.update()

    def _local_bounds(self, x, y):
        """A useful initial room/corridor view, without changing robot pose."""
        for room in self._scene.get('rooms', []):
            candidate = room.get('bounds', [])
            if (isinstance(candidate, (list, tuple)) and len(candidate) == 4
                    and all(_finite(v) for v in candidate)
                    and candidate[0] <= x <= candidate[2]
                    and candidate[1] <= y <= candidate[3]):
                return (candidate[0]-.5, candidate[1]-.5,
                        candidate[2]+.5, candidate[3]+.5)
        return (x-2., y-2., x+2., y+2.)

    def zoom_by(self, factor, anchor=None):
        """Zoom around a widget pixel (the centre by default), retaining pan."""
        if not _finite(factor) or factor <= 0:
            raise ValueError('Map zoom factor must be finite and positive')
        anchor = anchor if isinstance(anchor, QPointF) else QPointF(self.width()/2, self.height()/2)
        old_zoom = self._zoom
        self._zoom = max(.5, min(20., old_zoom*factor))
        ratio = self._zoom / old_zoom
        self._pan[0] = anchor.x()-self.width()/2-(anchor.x()-self.width()/2-self._pan[0])*ratio
        self._pan[1] = anchor.y()-self.height()/2-(anchor.y()-self.height()/2-self._pan[1])*ratio
        self._manual_view = True
        self._default_focus_pending = False
        self.update()

    def _xy(self, x, y):
        cx, cy, scale = self._transform
        return QPointF(self.width()/2+(x-cx)*scale+self._pan[0],
                       self.height()/2-(y-cy)*scale+self._pan[1])

    def _rect(self, bounds):
        xmin, ymin, xmax, ymax = bounds
        a, b = self._xy(xmin, ymax), self._xy(xmax, ymin)
        return QRectF(a, b).normalized()

    def _paint_static(self, painter):
        """Static room/wall drawing, rebuilt only when the map view changes."""
        painter.fillRect(self.rect(), QColor('#101519'))
        painter.setPen(QPen(QColor('#69757E'), 1))
        painter.setBrush(QColor('#1E282E'))
        for room in self._scene.get('rooms', []):
            rb = room.get('bounds', [])
            if len(rb) == 4 and all(_finite(v) for v in rb):
                rect = self._rect(rb)
                painter.drawRect(rect)
                painter.setPen(QColor('#BFC9CD'))
                painter.drawText(rect.adjusted(3, 3, -3, -3), Qt.AlignmentFlag.AlignCenter, str(room.get('id', '')))
                painter.setPen(QPen(QColor('#69757E'), 1))
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QColor('#727E85'))
        for box in self._scene.get('boxes', []):
            if not box.get('collision', True) or box.get('dynamic_door'):
                continue
            center, size = box.get('center', []), box.get('size', [])
            if len(center) != 3 or len(size) != 3 or not all(_finite(v) for v in center+size):
                continue
            x, y, z = center
            dx, dy, dz = size
            if z+dz/2 < .15 or z-dz/2 > self._scene.get('robot_navigation_height', 1.6):
                continue
            painter.drawRect(self._rect((x-dx/2, y-dy/2, x+dx/2, y+dy/2)))

    def paintEvent(self, event):
        bounds = self._view_bounds or self._scene.get('bounds', [-1, -1, 1, 1])
        if not isinstance(bounds, (list, tuple)) or len(bounds) != 4 or not all(_finite(v) for v in bounds):
            bounds = [-1, -1, 1, 1]
        xmin, ymin, xmax, ymax = bounds
        scale = min(max(1, self.width()-36)/max(1., xmax-xmin),
                    max(1, self.height()-40)/max(1., ymax-ymin))*self._zoom
        self._transform = ((xmin+xmax)/2, (ymin+ymax)/2, scale)
        ratio = self.devicePixelRatioF()
        key = (self.width(), self.height(), ratio, self.font().toString(), self._transform, tuple(self._pan))
        if self._static_layer is None or key != self._static_key:
            self._static_layer = QPixmap(round(self.width()*ratio), round(self.height()*ratio))
            self._static_layer.setDevicePixelRatio(ratio)
            static = QPainter(self._static_layer)
            static.setFont(self.font())
            static.setRenderHint(QPainter.RenderHint.Antialiasing)
            self._paint_static(static)
            static.end()
            self._static_key = key
            self._static_build_count += 1
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.drawPixmap(0, 0, self._static_layer)
        painter.setBrush(QColor('#633934'))
        painter.setPen(QPen(QColor('#FF8F7E'), 1.5, Qt.PenStyle.DashLine))
        for obstacle in self._obstacles:
            radius = obstacle['radius_m']*scale
            painter.drawEllipse(self._xy(obstacle['x'], obstacle['y']), radius, radius)
        completed = set(self._progress.get('completed_target_ids', []))
        current = self._progress.get('current_target_id', self._progress.get('target_id'))
        for target in self._scene.get('inspection_targets', []):
            point = target.get('approach', target.get('position', []))
            if (target.get('id') not in completed and target.get('id') != current
                    or not isinstance(point, (list, tuple)) or len(point) < 2
                    or not all(_finite(v) for v in point[:2])):
                continue
            painter.setBrush(QColor('#86ADDF' if target['id'] in completed else COLORS['yellow']))
            painter.setPen(QPen(QColor(COLORS['surface']), 1.))
            painter.drawEllipse(self._xy(*point[:2]), 4., 4.)
        if self._route:
            path = QPainterPath(self._xy(*self._route[0]))
            for point in self._route[1:]:
                path.lineTo(self._xy(*point))
            painter.setBrush(Qt.BrushStyle.NoBrush)
            painter.setPen(QPen(QColor('#101519'), 6.))
            painter.drawPath(path)
            painter.setPen(QPen(QColor('#FFD166'), 3.))
            painter.drawPath(path)
        if self._target:
            p = self._xy(*self._target)
            painter.setBrush(QColor(COLORS['yellow']))
            painter.setPen(QPen(QColor(COLORS['ink']), 1.2))
            painter.drawEllipse(p, 4.5, 4.5)
        if self._pose:
            x, y, yaw = self._pose
            radius = max(5., .3*scale)
            p = self._xy(x, y)
            points = [QPointF(p.x()+radius*math.cos(yaw+a), p.y()-radius*math.sin(yaw+a))
                      for a in (0, 2.5, -2.5)]
            painter.setBrush(QColor('#FF7565'))
            painter.setPen(QPen(QColor(COLORS['surface']), 1))
            painter.drawPolygon(QPolygonF(points))
        painter.fillRect(QRectF(0, 0, self.width(), 24), QColor('#D9101519'))
        painter.setPen(QColor('#D7DFE2'))
        painter.drawText(QRectF(10, 5, self.width()-20, 16), Qt.AlignmentFlag.AlignLeft,
                         'SIMULATION · ROUTE MAP')
        # A metric scale communicates zoom without raw telemetry or extra widgets.
        desired = max(.001, 64./scale)
        magnitude = 10.**math.floor(math.log10(desired))
        metres = next(v*magnitude for v in (1., 2., 5., 10.) if v*magnitude >= desired)
        bar = min(self.width()-24., metres*scale)
        painter.fillRect(QRectF(6, self.height()-35, bar+16, 31), QColor('#E8101519'))
        painter.setPen(QPen(QColor('#D7DFE2'), 1.5))
        y = self.height()-10
        painter.drawLine(QPointF(14, y), QPointF(14+bar, y))
        for x in (14, 14+bar):
            painter.drawLine(QPointF(x, y-3), QPointF(x, y+3))
        painter.drawText(QRectF(14, y-21, bar+4, 16), Qt.AlignmentFlag.AlignLeft, f'{metres:g} m')
        painter.end()

    def wheelEvent(self, event):
        delta = event.angleDelta().y() or event.pixelDelta().y()*4
        self.zoom_by(math.exp(max(-1200., min(1200., delta))/600.), event.position())
        event.accept()

    def mousePressEvent(self, event):
        if event.button() in (Qt.MouseButton.LeftButton, Qt.MouseButton.MiddleButton, Qt.MouseButton.RightButton):
            self._last = event.position()
            self.setCursor(Qt.CursorShape.ClosedHandCursor)
            event.accept()
        else:
            super().mousePressEvent(event)

    def mouseReleaseEvent(self, event):
        self._last = None
        self.setCursor(Qt.CursorShape.OpenHandCursor)
        event.accept()

    def mouseMoveEvent(self, event):
        if self._last is None:
            return
        point = event.position()
        self._pan[0] += point.x()-self._last.x()
        self._pan[1] += point.y()-self._last.y()
        self._last = point
        self._manual_view = True
        self._default_focus_pending = False
        self.update()
        event.accept()


__all__ = ['FacilityPanel', 'FacilityMap', 'SCENES']
