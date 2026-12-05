#!/usr/bin/env python3
"""Offline Qt checks for contextual navigation and simulation-only actions."""
import os
from pathlib import Path
import sys
from types import SimpleNamespace

os.environ['QT_QPA_PLATFORM'] = 'offscreen'
ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'scripts'))

from PySide6.QtWidgets import QApplication, QTabWidget, QWidget
from animalroom_actions import FacilityActions
from animalroom_workspace import FacilityWorkspace


def main():
    app = QApplication.instance() or QApplication([])
    actions = FacilityActions()
    events = []
    for name in ('preview', 'run', 'pause', 'stop', 'skip', 'reset', 'obstacle', 'clear_obstacles', 'plan'):
        getattr(actions, name+'_requested').connect(lambda name=name: events.append(name))
    assert not any(button.isEnabled() for button in actions.buttons.values())
    plan = {'kind': 'dengo_patrol_mission', 'target_ids': ['A', 'B']}
    actions.set_state(active=True, ready=True, plan=plan)
    assert actions.buttons['preview'].isEnabled() and actions.buttons['run'].isEnabled()
    assert not actions.buttons['pause'].isEnabled()
    actions.buttons['preview'].click()
    assert events == ['preview']
    actions.set_state(active=True, ready=True, plan=plan,
                      status={'state': 'running', 'current_target_id': 'A', 'progress': .4})
    assert not actions.buttons['run'].isEnabled()
    assert actions.buttons['pause'].isEnabled() and actions.buttons['skip'].isEnabled()
    assert actions.progress.value() == 400
    actions.buttons['pause'].click()
    actions.set_state(active=True, ready=True, plan=plan, status={'state': 'blocked'})
    assert actions.buttons['pause'].text() == 'Resume'
    assert actions.buttons['pause'].isEnabled()
    actions.buttons['pause'].click()
    actions.set_state(active=True, ready=True, busy=True, plan=plan, status={'state': 'paused'})
    assert not any(button.isEnabled() for button in actions.buttons.values())
    actions.set_state(active=True, ready=True, plan={'target': {'id': 'A'}}, status={'state': 'running'})
    assert not actions.buttons['skip'].isEnabled() and not actions.buttons['obstacle'].isEnabled()
    assert events == ['preview', 'pause', 'pause'], 'State refresh must never start a task'

    # The navigation API only selects tabs. There is deliberately no client,
    # renderer or run object available for it to call.
    tabs = QTabWidget()
    for title in ('Plan', 'Overview', 'Actions', 'Facility', 'Data', 'Sim actions'):
        tabs.addTab(QWidget(), title)
    workspace = FacilityWorkspace.__new__(FacilityWorkspace)
    workspace.active = True
    workspace.tab_index, workspace.data_tab_index, workspace.actions_tab_index = 3, 4, 5
    workspace.window = SimpleNamespace(tabs=tabs)
    workspace._update_actions = lambda *args: None
    for role, expected in ((0, 3), (1, 4), (2, 5), (3, 3)):
        assert workspace.navigate_role(role)
        assert tabs.currentIndex() == expected
        assert workspace.role_for_tab(expected) == (0 if role == 3 else role)
    assert not workspace.navigate_role(10)
    workspace.active = False
    assert not workspace.navigate_role(0)
    assert workspace.role_for_tab(2) == 2
    actions.close()
    tabs.close()
    app.processEvents()
    print('PASS: contextual navigation, explicit action intents, state transitions, no hardware access')


if __name__ == '__main__':
    main()
