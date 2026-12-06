#!/usr/bin/env python3
"""Real voice-panel/dashboard integration with speech disabled and no devices."""
import json
import os
from pathlib import Path
import sys
import tempfile
from unittest.mock import patch

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'scripts'))

from PySide6.QtWidgets import QApplication
from engineer_voice import EngineerVoice
import welfare_dashboard_ui_check as welfare_check


def main():
    voices, layouts, reports = [], [], []
    original = welfare_check.run_dashboard
    with tempfile.TemporaryDirectory(prefix='engineer-voice-dashboard-') as temporary:
        settings = Path(temporary)/'voice.ini'

        def voice_factory(parent, **unused):
            voice = EngineerVoice(parent, settings_path=settings, enabled_default=False)
            voices.append(voice)
            return voice

        def run_dashboard(*args, **kwargs):
            helpers = kwargs['helpers']
            helpers['engineer_voice_factory'] = voice_factory
            inspect = helpers['on_window_ready']
            save_report = helpers['save_report']

            def ready(window):
                window.resize(1280, 800)
                QApplication.instance().processEvents()
                voice = window.engineer_voice
                panel = voice.panel()
                assert voice.enabled is False
                assert panel.isVisible()
                assert panel.height() <= 140, panel.height()
                assert panel.width() <= 420, panel.width()
                assert window.tabs.height() >= 200, window.tabs.height()
                assert window.tabs.geometry().bottom() < panel.geometry().top()
                layouts.append({'voice_height': panel.height(), 'voice_width':panel.width(),
                                'tabs_height':window.tabs.height()})
                assert window._voice_execution_id({'boot_id':'boot','session_id':'session',
                    'request_id':'stop-command','target_request_id':'motion'})=='boot:session:motion'
                with patch.object(voice, 'notify', wraps=voice.notify) as spoken:
                    with patch.object(window.trial_client, 'execute', side_effect=OSError('injected unknown write')):
                        window.execute_current_plan()
                    with patch.object(window.trial_client, 'stop', side_effect=OSError('injected unknown stop')):
                        window.stop_current_plan()
                    keys = [call.args[0] for call in spoken.call_args_list]
                    assert 'execution_rejected' in keys and 'stop_request_failed' in keys
                    assert 'execution_started' not in keys and 'stop_confirmed' not in keys
                view = window.trial_client.poll()
                view.update(connected=True, prepare_error='injected asynchronous refusal')
                window._voice_preview_id='prepare-fixture'
                with (patch.object(window.trial_client,'poll',return_value=view),
                      patch.object(voice,'notify',wraps=voice.notify) as spoken):
                    window.refresh_trial();window.refresh_trial()
                    assert [call.args[0] for call in spoken.call_args_list].count('preview_failed')==1
                window._voice_preview_id='';window._voice_preview_failure_id=None
                inspect(window)

            def record(path, report):
                reports.append(report)
                save_report(path, report)

            helpers['on_window_ready'] = ready
            helpers['save_report'] = record
            return original(*args, **kwargs)

        welfare_check.run_dashboard = run_dashboard
        try:
            with (patch('engineer_voice.QProcess.start', side_effect=AssertionError('No speech child allowed')),
                  patch('PySide6.QtMultimedia.QAudioOutput', side_effect=AssertionError('No audio allowed'))):
                welfare_check.main()
        finally:
            welfare_check.run_dashboard = original
        assert voices and all(voice.status()['closed'] for voice in voices)
        assert all(voice.worker is None and voice.player is None for voice in voices)
        assert reports[-1]['engineer_voice']['status']['closed'] is True
        assert reports[-1]['engineer_voice']['integration_error'] is None
        print(json.dumps({'passed': True, 'audio_opened':False,
                          'real_voice_panel':True, 'layout':layouts,
                          'voice_report':reports[-1]['engineer_voice']}))


if __name__ == '__main__':
    main()
