"""Facility task controls. Emits UI intent only; never opens a robot interface."""
import math

from PySide6.QtCore import Signal
from PySide6.QtWidgets import (QWidget, QVBoxLayout, QGridLayout, QGroupBox,
                               QLabel, QPushButton, QProgressBar)


class FacilityActions(QWidget):
    preview_requested = Signal()
    run_requested = Signal()
    pause_requested = Signal()
    stop_requested = Signal()
    skip_requested = Signal()
    reset_requested = Signal()
    obstacle_requested = Signal()
    clear_obstacles_requested = Signal()
    plan_requested = Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(14, 18, 14, 18)
        layout.setSpacing(14)
        eyebrow = QLabel('FACILITY / SIMULATION')
        eyebrow.setObjectName('eyebrow')
        layout.addWidget(eyebrow)
        self.title = QLabel('Mission actions')
        self.title.setObjectName('sectionTitle')
        self.title.setWordWrap(True)
        layout.addWidget(self.title)
        self.note = QLabel('Plan a cage visit or patrol, then preview or run it here.')
        self.note.setWordWrap(True)
        layout.addWidget(self.note)
        self.progress = QProgressBar()
        self.progress.setRange(0, 1000)
        self.progress.setTextVisible(False)
        layout.addWidget(self.progress)
        self.status = QLabel('Ready to plan')
        self.status.setWordWrap(True)
        layout.addWidget(self.status)
        controls = QGridLayout()
        self.buttons = {}
        for index, (name, title, signal) in enumerate((
            ('preview', 'Preview plan', self.preview_requested),
            ('run', 'Run simulation', self.run_requested),
            ('pause', 'Pause', self.pause_requested),
            ('stop', 'Stop simulation', self.stop_requested),
            ('skip', 'Skip current cage', self.skip_requested),
            ('reset', 'Reset simulation', self.reset_requested),
        )):
            button = QPushButton(title)
            button.setObjectName('facilityAction_'+name)
            button.setMinimumHeight(42)
            button.clicked.connect(signal)
            controls.addWidget(button, index//2, index%2)
            self.buttons[name] = button
        layout.addLayout(controls)
        self.queue = QLabel('No patrol queue')
        self.queue.setWordWrap(True)
        layout.addWidget(self.queue)
        obstacles = QGroupBox('Simulated obstacles')
        obstacle_layout = QVBoxLayout(obstacles)
        for name, title, signal in (
            ('obstacle', 'Add obstacle ahead', self.obstacle_requested),
            ('clear', 'Clear simulated obstacles', self.clear_obstacles_requested),
        ):
            button = QPushButton(title)
            button.setMinimumHeight(38)
            button.clicked.connect(signal)
            self.buttons[name] = button
            obstacle_layout.addWidget(button)
        layout.addWidget(obstacles)
        self.plan_button = QPushButton('Open planning & patrol queue')
        self.plan_button.setMinimumHeight(42)
        self.plan_button.clicked.connect(self.plan_requested)
        layout.addWidget(self.plan_button)
        label = QLabel('Simulation only · robot outputs disconnected')
        label.setWordWrap(True)
        label.setObjectName('facilitySimulationNotice')
        layout.addWidget(label)
        layout.addStretch(1)
        self.set_state()

    def set_state(self, *, active=False, ready=False, busy=False, plan=None,
                  status=None, previewing=False, error=None, obstacles=False):
        plan, status = plan or {}, status or {}
        state = status.get('state', 'idle')
        running = state == 'running'
        resumable = state in ('paused', 'blocked')
        in_progress = running or resumable
        usable = active and ready and not busy
        patrol = plan.get('kind') == 'dengo_patrol_mission'
        laboratory = plan.get('kind') == 'dengo_lab_mission'
        target = status.get('current_target_id') or (plan.get('target') or {}).get('id')
        targets = plan.get('target_ids') or []
        self.title.setText('Laboratory workflow' if laboratory else 'Patrol mission' if patrol else 'Cage inspection' if plan else 'Mission actions')
        self.note.setText((('Current checkpoint: ' if laboratory else 'Current cage: ')+str(target)) if target else
                          (f'{len(targets)} cages in this patrol' if targets else 'Choose a cage or patrol in Plan.'))
        caption = ('Working locally…' if busy else str(state).capitalize())
        stage = status.get('stage')
        if stage and stage != state:
            caption += ' · '+str(stage).replace('_', ' ')
        if previewing and plan:
            caption += ' · preview'
        if error:
            caption += '\n'+str(error)
        elif status.get('blocked_reason'):
            caption += '\n'+str(status['blocked_reason'])
        self.status.setText(caption)
        progress = status.get('progress', 0.)
        progress = progress if isinstance(progress, (float, int)) and math.isfinite(progress) else 0.
        self.progress.setValue(round(1000*max(0., min(1., progress))))
        enabled = dict(preview=usable and bool(plan) and not in_progress,
                       run=usable and bool(plan) and not in_progress,
                       pause=usable and in_progress,
                       stop=usable and in_progress,
                       skip=usable and patrol and in_progress,
                       reset=usable,
                       obstacle=usable and (patrol or laboratory) and in_progress,
                       clear=usable and bool(obstacles))
        for name, button in self.buttons.items():
            button.setEnabled(enabled[name])
        self.buttons['pause'].setText('Resume' if resumable else 'Pause')
        self.plan_button.setEnabled(active)
        if targets:
            completed = status.get('completed_count', 0)
            skipped = status.get('skipped_count', 0)
            noun = 'checkpoints' if laboratory else 'cages'
            self.queue.setText(f'{completed}/{len(targets)} {noun} complete · {skipped} skipped\n'+' → '.join(map(str, targets)))
        else:
            self.queue.setText('Single cage visit' if plan else 'No patrol queue')
