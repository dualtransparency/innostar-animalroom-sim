#!/usr/bin/env python3
"""Offline Qt-only microbenchmark. No model, device, service or motion client."""
import argparse
import json
import os
from pathlib import Path
import sys
import time

os.environ['QT_QPA_PLATFORM'] = 'offscreen'
ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'scripts'))

from PySide6.QtGui import QImage, QColor
from PySide6.QtWidgets import QApplication
from animalroom_modalities import FacilityModalities
from animalroom_panel import FacilityPanel, FacilityMap


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    app = QApplication.instance() or QApplication([])
    image = QImage(960, 540, QImage.Format.Format_RGB888)
    image.fill(QColor('#CA0000'))
    data = FacilityModalities()
    data.resize(420, 1400)
    stamp = 1_000_000_000
    snapshot = {'modalities': {key: {'valid': True, 'fresh': True, 'source_stamp_ns': stamp, 'data': {}}
                              for key in ('zed', 'zed_depth', 'thermal')},
                'image_refs': {key: {'valid': True, 'source_stamp_ns': stamp}
                               for key in ('left', 'depth', 'thermal')}}
    images = dict.fromkeys(('left', 'depth', 'thermal'), image)
    simulated = dict.fromkeys(('rgb', 'depth'), image)
    copies, scales = [0], [0]
    for tile in list(data.sim_tiles.values())+list(data.measured_tiles.values()):
        original = tile._scale_image
        def count(original=original):
            scales[0] += 1
            return original()
        tile._scale_image = count
    output = {'benchmark': 'offline Qt repeat update; no device/native model', 'iterations': 100}
    for visible in (False, True):
        data.setVisible(visible)
        app.processEvents()
        start, start_calls = time.perf_counter(), scales[0]
        for _ in range(100):
            data.set_simulation({'state': 'paused', 'elapsed_s': 1.}, [0., 0., 0.], 0., simulated)
            data.set_measured(snapshot, images, stamp+10_000_000)
            app.processEvents()
        output['visible_data' if visible else 'hidden_data'] = {
            'wall_ms': round(1000*(time.perf_counter()-start), 3), 'scale_method_calls': scales[0]-start_calls}
    data.close()
    scene = json.loads((ROOT/'external/innostar-animalroom-sim/assets/dogroom/scene.json').read_text())
    widget = FacilityMap()
    widget.resize(640, 180)
    widget.set_scene(scene)
    widget.set_pose(scene['robot_spawn'])
    widget.show()
    app.processEvents()
    started = time.perf_counter()
    for _ in range(60):
        widget.grab()
    output['map_static_repaint'] = {'iterations': 60, 'scene_boxes': len(scene.get('boxes', [])),
                                     'wall_ms': round(1000*(time.perf_counter()-started), 3)}
    panel = FacilityPanel()
    panel.set_scene('dog', scene)
    targets = [target['id'] for target in scene['inspection_targets'] if '-U-' in target['id']][:8]
    panel.set_queue(targets)
    queue_calls = [0]
    refresh = panel._refresh_queue
    def refresh_counted():
        queue_calls[0] += 1
        refresh()
    panel._refresh_queue = refresh_counted
    started = time.perf_counter()
    for i in range(100):
        panel.set_status({'state': 'running', 'current_target_id': targets[0], 'elapsed_s': i/10.,
                           'completed_target_ids': [], 'skipped_target_ids': []})
    output['queue_updates'] = {'wall_ms': round(1000*(time.perf_counter()-started), 3),
                               'queue_rebuild_calls': queue_calls[0]}
    widget.close()
    panel.close()
    target = Path(args.output)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(json.dumps(output, indent=2)+'\n')
    print(json.dumps(output))


if __name__ == '__main__':
    main()
