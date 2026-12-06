#!/usr/bin/env python3
"""Read-only Facility data presentation; callers supply every sample and image.

No device, file, telemetry service, motion client or network is opened here.
Measured freshness is checked against a supplied monotonic clock (or the local
monotonic clock), independently from the simulation clock. Decoded QImage
objects stay in their own source column; no synthetic thermal stream exists.
"""
import math
import time

from PySide6.QtCore import Qt
from PySide6.QtGui import QImage, QPixmap
from PySide6.QtWidgets import (QFrame, QWidget, QLabel, QVBoxLayout, QHBoxLayout,
                               QGridLayout, QProgressBar, QSizePolicy)


FRESHNESS_S = .5


def _dict(value):
    return value if isinstance(value, dict) else {}


def _finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _number(value, suffix='', digits=2):
    return f'{value:.{digits}f}{suffix}' if _finite(value) else '—'


def _label(text='', subtle=False):
    label = QLabel(text)
    label.setTextFormat(Qt.TextFormat.PlainText)
    label.setWordWrap(True)
    label.setMinimumWidth(0)
    label.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
    if subtle:
        label.setObjectName('dataSubtle')
    return label


def _fresh_record(record, now_ns):
    """Do not infer freshness from a valid flag or arrival time alone."""
    record = _dict(record)
    stamp = record.get('source_stamp_ns')
    age = (now_ns-stamp)/1e9 if _finite(now_ns) and _finite(stamp) else None
    fresh = (_finite(age) and 0 <= age <= FRESHNESS_S
             and record.get('valid') is True and record.get('fresh') is True)
    return bool(fresh), age


def _source(snapshot, name, now_ns):
    record = _dict(_dict(snapshot.get('modalities')).get(name))
    valid, age = _fresh_record(record, now_ns)
    if valid:
        note = f'Fresh · {age*1000:.0f} ms'
    elif _finite(age) and age > FRESHNESS_S:
        note = f'Stale · {age:.1f} s'
    elif _finite(age) and age < 0:
        note = 'Unavailable · future timestamp'
    else:
        note = 'Unavailable · '+str(record.get('reason') or 'no fresh sample').replace('_', ' ')[:90]
    return {'valid': valid, 'age_s': age, 'note': note,
            'source': name, 'data': _dict(record.get('data')), 'record': record}


def _decoded_image(images, key):
    value = _dict(images).get(key)
    if isinstance(value, dict):
        value = value.get('image')
    return value if isinstance(value, QImage) and not value.isNull() else None


class _ImageTile(QFrame):
    def __init__(self, title, parent=None):
        super().__init__(parent)
        self.setObjectName('dataImageTile')
        self.setMinimumWidth(0)
        self.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(7, 7, 7, 7)
        layout.setSpacing(4)
        self.title = _label(title)
        self.title.setObjectName('dataTileTitle')
        layout.addWidget(self.title)
        self.preview = QLabel('Unavailable')
        self.preview.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.preview.setMinimumSize(0, 90)
        self.preview.setMaximumHeight(140)
        self.preview.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Expanding)
        self.preview.setObjectName('dataImage')
        layout.addWidget(self.preview)
        self.note = _label('', True)
        layout.addWidget(self.note)
        self.image = None
        self._image_key = None
        self._scaled_key = None
        self._scale_count = 0

    def set_image(self, image, note, unavailable='Unavailable'):
        valid = isinstance(image, QImage) and not image.isNull()
        key = image.cacheKey() if valid else None
        if self.note.text() != note:
            self.note.setText(note)
            self.note.setToolTip(note)
        if key != self._image_key:
            # QImage's implicit sharing retains the supplied frame without a
            # deep bitmap copy; later caller mutation detaches automatically.
            self.image = QImage(image) if valid else None
            self._image_key = key
            self._scaled_key = None
            self.preview.clear()
            if valid and self.isVisible():
                self._scale_image()
        if self.image is None and self.preview.text() != unavailable:
            self.preview.setText(unavailable)
        elif valid and self.isVisible() and self._scaled_key != (key, self.preview.width(), self.preview.height()):
            self._scale_image()

    def _scale_image(self):
        if self.image is None or not self.isVisible():
            return
        key = (self._image_key, self.preview.width(), self.preview.height())
        if key != self._scaled_key:
            self.preview.setPixmap(QPixmap.fromImage(self.image).scaled(
                max(1, key[1]), max(1, key[2]),
                Qt.AspectRatioMode.KeepAspectRatio, Qt.TransformationMode.SmoothTransformation))
            self._scaled_key = key
            self._scale_count += 1

    def showEvent(self, event):
        super().showEvent(event)
        self._scale_image()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._scale_image()


class FacilityModalities(QWidget):
    """Single-window source-separated telemetry and synthetic camera display.

    ``set_simulation(status, pose, distance=None, images=None)`` accepts a
    mission status, a frame with ``base_pose`` or an ``[x,y,yaw]`` pose, and a
    travelled distance in metres (or a dict with ``path_m``). Synthetic image
    keys are ``rgb`` and ``depth``; all other keys, including thermal, are
    ignored. Each image is a decoded QImage or ``{'image': QImage,
    'target_id': str, 'captured_sim_s': float}``. These are last inspection
    captures, not a live camera feed; missing capture metadata stays unknown.

    ``set_measured(snapshot, images=None, now_ns=None)`` accepts the existing
    digital-twin snapshot schema and decoded ``left``, ``depth``, ``thermal``
    images. Both source and image metadata must be fresh/valid. A thumbnail
    without matching metadata is hidden. Measured odometry remains explicitly
    local; it is never substituted for the simulated facility-map pose.

    ``set_data(simulation, measured)`` is a convenience wrapper. Dictionaries
    contain the argument names above; measured may also be the snapshot itself.
    ``state`` exposes the displayed provenance/validity for tests and reports.
    No method emits a control signal or stores files.
    """
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName('facilityData')
        self.setMinimumWidth(0)
        self.setStyleSheet('''
            QWidget#facilityData { background:#FFFEF4; }
            QWidget#facilityData QLabel { color:#28231F; border:0; background:transparent; }
            QWidget#facilityData QLabel#dataTitle { color:#CA0000; font-size:12px; font-weight:600; }
            QWidget#facilityData QLabel#dataSubtle { color:#817466; font-size:10px; }
            QWidget#facilityData QLabel#dataTileTitle { font-size:11px; font-weight:600; }
            QFrame#dataImageTile { background:#FEF7E9; border:1px solid #DED1BC; border-radius:9px; }
            QWidget#facilityData QLabel#dataImage { background:#EEE3D0; border-radius:5px; color:#817466; font-size:11px; }
            QWidget#facilityData QProgressBar { border:0; background:#EDE0CB; max-height:5px; border-radius:2px; }
            QWidget#facilityData QProgressBar::chunk { background:#CA0000; }
        ''')
        self.state = {'simulation': {}, 'measured': {}}
        self.camera_preview_enabled = True
        layout = QVBoxLayout(self)
        layout.setContentsMargins(10, 10, 10, 10)
        layout.setSpacing(9)
        layout.setAlignment(Qt.AlignmentFlag.AlignTop)
        self.map_heading = self._heading(layout, 'SIMULATION / FACILITY MAP')
        self.sim_task = _label('No simulated mission.')
        layout.addWidget(self.sim_task)
        self.sim_progress = QProgressBar()
        self.sim_progress.setRange(0, 1000)
        self.sim_progress.setTextVisible(False)
        layout.addWidget(self.sim_progress)
        self.sim_pose = _label('Map pose unavailable.', True)
        layout.addWidget(self.sim_pose)
        self.sim_tiles = {key: _ImageTile(title) for key, title in
                          (('rgb', 'Synthetic RGB'), ('depth', 'Ideal geometric depth'))}
        grid = QGridLayout()
        grid.setContentsMargins(0, 0, 0, 0)
        for i, tile in enumerate(self.sim_tiles.values()):
            grid.addWidget(tile, 0, i)
            grid.setColumnStretch(i, 1)
        layout.addLayout(grid)
        self.sim_note = _label('Estimated camera mounting · no simulated temperature or animal-health measurement.', True)
        layout.addWidget(self.sim_note)
        self._heading(layout, 'MEASURED / REAL ROBOT · READ ONLY')
        self.measured_note = _label('Waiting for supplied telemetry. Sensors are not started by this view.', True)
        layout.addWidget(self.measured_note)
        self.measured_tiles = {key: _ImageTile(title) for key, title in
                              (('left', 'ZED RGB'), ('depth', 'ZED stereo depth estimate'),
                               ('thermal', 'Tiny-1C thermal'))}
        grid = QGridLayout()
        grid.setContentsMargins(0, 0, 0, 0)
        grid.addWidget(self.measured_tiles['left'], 0, 0)
        grid.addWidget(self.measured_tiles['depth'], 0, 1)
        grid.addWidget(self.measured_tiles['thermal'], 1, 0, 1, 2)
        grid.setColumnStretch(0, 1)
        grid.setColumnStretch(1, 1)
        layout.addLayout(grid)
        self.thermal_note = _label('', True)
        self.odom_note = _label('', True)
        self.imu_note = _label('', True)
        self.range_note = _label('', True)
        for label in (self.thermal_note, self.odom_note, self.imu_note, self.range_note):
            layout.addWidget(label)
        self.set_simulation({}, {})
        self.set_measured({})

    @staticmethod
    def _heading(layout, title):
        label = _label(title)
        label.setObjectName('dataTitle')
        layout.addWidget(label)
        return label

    def set_data(self, simulation=None, measured=None):
        simulation, measured = _dict(simulation), _dict(measured)
        self.set_simulation(simulation.get('status'), simulation.get('pose'),
                            simulation.get('distance'), simulation.get('images'))
        self.set_measured(measured.get('snapshot', measured), measured.get('images'), measured.get('now_ns'))

    def set_camera_preview(self, enabled):
        self.camera_preview_enabled = bool(enabled)
        if not enabled:
            for tiles in (self.sim_tiles,self.measured_tiles):
                for tile in tiles.values():
                    tile.set_image(None,'CAMERA PREVIEW · OFF','Preview off')
            for group in ('simulation','measured'):
                previous = self.state.get(group,{})
                previous['images'] = {key:False for key in previous.get('images',{})}

    def set_simulation(self, status, pose, distance=None, images=None):
        status = _dict(status)
        measured = status.get('source') == 'measured_robot_feedback'
        stale = measured and status.get('stale') is True
        self.map_heading.setText('MEASURED / MANUALLY ALIGNED MAP' if measured else 'SIMULATION / FACILITY MAP')
        self.sim_note.setText('Manual starting alignment · odometry drift remains. Missing or stale joints retain an unverified display pose.'
                             if measured else 'Estimated camera mounting · no simulated temperature or animal-health measurement.')
        if measured:
            images = {}  # Never show old synthetic captures as measured inspection results.
        xyz, yaw = [], None
        if isinstance(pose, (list, tuple)) and len(pose) >= 3:
            xyz, yaw = list(pose[:2]), pose[2]
        elif isinstance(pose, dict):
            base = _dict(pose.get('base_pose', pose))
            xyz = base.get('xyz', [base.get('x_m'), base.get('y_m')])
            yaw = base.get('yaw_rad')
            q = base.get('quaternion_wxyz')
            if isinstance(q, (tuple, list)) and len(q) == 4 and all(_finite(v) for v in q):
                yaw = math.atan2(2*(q[0]*q[3]+q[1]*q[2]), 1-2*(q[2]*q[2]+q[3]*q[3]))
        pose_valid = isinstance(xyz, (list, tuple)) and len(xyz) >= 2 and all(_finite(v) for v in xyz[:2]) and _finite(yaw)
        path = distance.get('path_m') if isinstance(distance, dict) else distance
        state = str(status.get('state', 'idle'))
        stage = str(status.get('stage', 'No simulated mission')).replace('_', ' ')
        elapsed = status.get('elapsed_s')
        target = status.get('current_target_id') or status.get('target_id') or ''
        self.sim_task.setText(f'{state.capitalize()} · {stage}'+('\n'+str(target) if target else ''))
        progress = status.get('progress')
        self.sim_progress.setValue(round(1000*max(0., min(1., progress))) if _finite(progress) else 0)
        prefix = 'Held map' if stale else 'Aligned measured map' if measured else 'Estimated map'
        self.sim_pose.setText((f'{prefix} X {_number(xyz[0])} · Y {_number(xyz[1])} m · '
                              f'yaw {_number(math.degrees(yaw), "°", 1)}' if pose_valid else 'Estimated map pose unavailable.')+
                             f'\nPath {_number(path, " m")} · {_number(elapsed, " s", 1)} '+('elapsed' if measured else 'simulated')+
                             (' · feedback stale / last pose only' if stale else ''))
        displayed, captures = {}, {}
        for key, tile in self.sim_tiles.items():
            image = _decoded_image(images, key) if self.camera_preview_enabled else None
            metadata = _dict(_dict(images).get(key)) if image is not None else {}
            target = metadata.get('target_id')
            target = target if isinstance(target, str) and target else None
            captured = metadata.get('captured_sim_s')
            captured = captured if _finite(captured) and captured >= 0 else None
            provenance = ('LAST INSPECTION CAPTURE · '+(target or 'target unknown')+'\n'+
                          (f't = {captured:.1f} s simulated' if captured is not None else 'capture time unknown'))
            description = 'Synthetic RGB' if key == 'rgb' else 'Ideal MuJoCo depth · metres'
            tile.set_image(image, ('CAMERA PREVIEW · OFF' if not self.camera_preview_enabled else
                                  'SYNTHETIC CAPTURE DISABLED · measured streams below' if measured else
                                  provenance+' · '+description if image is not None else 'SIMULATED · no inspection capture'),
                           'No synthetic frame' if self.camera_preview_enabled else 'Preview off')
            displayed[key] = image is not None
            captures[key] = {'available': image is not None, 'target_id': target,
                             'captured_sim_s': captured, 'source': 'simulation', 'live_feed': False}
        self.state['simulation'] = {'source': 'measured_robot_feedback' if measured else 'simulation',
                                    'state': state, 'pose_valid': pose_valid and not stale, 'held_pose': stale,
                                    'pose_xyyaw': [*xyz[:2], yaw] if pose_valid else None,
                                    'path_m': path if _finite(path) else None, 'images': displayed,
                                    'captures': captures,
                                    'thermal_available': False, 'hardware_execution_available': False}

    def set_measured(self, snapshot, images=None, now_ns=None):
        snapshot = _dict(snapshot)
        now = time.monotonic_ns() if now_ns is None else now_ns
        sources = {key: _source(snapshot, key, now) for key in
                   ('zed', 'zed_depth', 'thermal', 'zed_imu', 'distance', 'wheel_odometry', 'wheel_imu_odometry')}
        refs = _dict(snapshot.get('image_refs'))
        displayed = {}
        for key, source_key in (('left', 'zed'), ('depth', 'zed_depth'), ('thermal', 'thermal')):
            source = sources[source_key]
            ref = _dict(refs.get(key))
            stamp = ref.get('source_stamp_ns')
            age = (now-stamp)/1e9 if _finite(now) and _finite(stamp) else None
            metadata_ok = source['valid'] and ref.get('valid') is True and _finite(age) and 0 <= age <= FRESHNESS_S
            image = _decoded_image(images, key) if self.camera_preview_enabled and metadata_ok else None
            title = 'REAL SENSOR · '+source['note']
            if source['valid'] and not metadata_ok:
                title += ' · image metadata unavailable'
            elif metadata_ok and image is None:
                title += ' · image unavailable'
            self.measured_tiles[key].set_image(image,title if self.camera_preview_enabled else 'CAMERA PREVIEW · OFF',
                                             'No current measured frame' if self.camera_preview_enabled else 'Preview off')
            displayed[key] = image is not None
        source_count = sum(source['valid'] for source in sources.values())
        aligned = self.state.get('simulation', {}).get('source') == 'measured_robot_feedback'
        self.measured_note.setText(f'{source_count}/{len(sources)} fresh supplied streams · 0.5 s freshness window.\n'+
                                  ('Map pose uses manual start alignment; global localization and drift correction remain unverified.' if aligned else
                                   'Measured local odometry is not registered to this simulated facility map.'))
        thermal = sources['thermal']
        temperature = _dict(thermal['data'].get('temperature'))
        low, high = temperature.get('min_c'), temperature.get('max_c')
        temperature_valid = (thermal['valid'] and temperature.get('available') is True
                             and temperature.get('unit') == 'degC' and _finite(low) and _finite(high) and low <= high)
        self.thermal_note.setText(('Thermal sensor temperature '+_number(low, ' to ', 1)+_number(high, ' °C', 1)+
                                  (' · accuracy verified' if temperature.get('calibration_verified') is True else ' · accuracy unverified'))
                                 if temperature_valid else 'Thermal temperature unavailable · never estimated from displayed colours.')
        odom = sources['wheel_imu_odometry'] if sources['wheel_imu_odometry']['valid'] else sources['wheel_odometry']
        data = odom['data']
        odom_valid = odom['valid'] and all(_finite(data.get(key)) for key in ('x_m', 'y_m', 'yaw_rad'))
        self.odom_note.setText('MEASURED LOCAL ODOM · '+odom['note']+'\n'+
                              (f'X {data["x_m"]:.2f} · Y {data["y_m"]:.2f} m · yaw {math.degrees(data["yaw_rad"]):.1f}°'
                               if odom_valid else 'Position unavailable')+
                              ' · path '+_number(data.get('path_m') if odom_valid else None, ' m'))
        imu, data = sources['zed_imu'], sources['zed_imu']['data']
        yaw_valid = imu['valid'] and imu['record'].get('yaw_valid') is True and data.get('bias_ready') is True and _finite(data.get('yaw_rad'))
        self.imu_note.setText('MEASURED IMU · '+imu['note']+'\nRelative yaw '+
                             _number(math.degrees(data['yaw_rad']) if yaw_valid else None, '°', 1)+
                             ' · yaw rate '+_number(math.degrees(data['vertical_wz_rad_s'])
                                if imu['valid'] and _finite(data.get('vertical_wz_rad_s')) else None, '°/s', 1))
        ranges = sources['distance']
        channels = _dict(ranges['record'].get('channels'))
        range_values, direction_verified = {}, True
        for key in ('front', 'right', 'rear', 'left'):
            channel = _dict(channels.get(key))
            stamp = channel.get('source_stamp_ns')
            age = (now-stamp)/1e9 if _finite(now) and _finite(stamp) else None
            value = channel.get('distance_m')
            valid = ranges['valid'] and channel.get('valid') is True and _finite(age) and 0 <= age <= FRESHNESS_S and _finite(value) and value >= 0
            range_values[key] = value if valid else None
            direction_verified = direction_verified and channel.get('direction_verified') is True
        self.range_note.setText('MEASURED RANGE · '+ranges['note']+'\n'+
                               ' · '.join(key.capitalize()+' '+_number(value, ' m') for key, value in range_values.items())+
                               ('\nDirections verified' if direction_verified else '\nDirection mapping unverified'))
        self.state['measured'] = {'source': 'measured', 'now_ns': now, 'images': displayed,
                                  'streams': {key: {'valid': item['valid'], 'age_s': item['age_s'], 'note': item['note']}
                                              for key, item in sources.items()},
                                  'temperature_valid': temperature_valid, 'odometry_valid': odom_valid,
                                  'imu_yaw_valid': yaw_valid, 'ranges_m': range_values,
                                  'facility_localization_verified': False}


__all__ = ['FacilityModalities', 'FRESHNESS_S']
