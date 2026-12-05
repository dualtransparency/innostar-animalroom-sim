#!/usr/bin/env python3
"""Bounded, segmented odometry display data; no IO, clocks, or robot control.

Use one OdometryTrail per source. ``path_m`` is the source's session total;
``trace_path_m`` is only the length of currently retained, connected XY chords.
Neither is a ground-truth distance. A MapAnchor is a display transform, not a
localizer, drift correction, or permission to move the robot.
"""
from collections import deque
import copy
from dataclasses import dataclass
import math


def _finite(value):
    try:
        return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)
    except OverflowError:
        return False


def _text(value):
    return isinstance(value, str) and bool(value)


def _angle(value):
    return math.atan2(math.sin(value), math.cos(value))


@dataclass(frozen=True)
class MapAnchor:
    """Pose of the odom origin in map coordinates (metres and radians).

    ``transform`` rotates/translates an odom pose. ``from_correspondence`` can
    specify an observed odom pose and a manually known map pose. Both are just
    rigid coordinate changes; no state estimate is corrected or overwritten.
    """
    origin_x_m: float = 0.0
    origin_y_m: float = 0.0
    yaw_rad: float = 0.0

    def __post_init__(self):
        if not all(_finite(v) for v in (self.origin_x_m, self.origin_y_m, self.yaw_rad)):
            raise ValueError('Map anchor must contain finite metres/radians')

    def transform(self, x_m, y_m, yaw_rad=0.0):
        if not all(_finite(v) for v in (x_m, y_m, yaw_rad)):
            raise ValueError('Odom pose must contain finite metres/radians')
        c, s = math.cos(self.yaw_rad), math.sin(self.yaw_rad)
        x = self.origin_x_m+c*x_m-s*y_m
        y = self.origin_y_m+s*x_m+c*y_m
        if not _finite(x) or not _finite(y):
            raise ValueError('Transformed map coordinate is not finite')
        return dict(x_m=x, y_m=y, yaw_rad=_angle(_angle(yaw_rad)+_angle(self.yaw_rad)),
                    frame='map', display_transform_only=True, world_localized=False,
                    drift_corrected=False)

    @classmethod
    def from_correspondence(cls, odom_x_m, odom_y_m, odom_yaw_rad,
                            map_x_m, map_y_m, map_yaw_rad):
        values = (odom_x_m, odom_y_m, odom_yaw_rad, map_x_m, map_y_m, map_yaw_rad)
        if not all(_finite(v) for v in values):
            raise ValueError('Both corresponding poses must be finite')
        yaw = _angle(_angle(map_yaw_rad)-_angle(odom_yaw_rad))
        c, s = math.cos(yaw), math.sin(yaw)
        return cls(map_x_m-c*odom_x_m+s*odom_y_m,
                   map_y_m-s*odom_x_m-c*odom_y_m, yaw)

    @classmethod
    def from_reference(cls, current_odom_pose, known_map_start_pose):
        """Accept two {x_m, y_m, yaw_rad} dictionaries, including nonzero odom."""
        if not isinstance(current_odom_pose, dict) or not isinstance(known_map_start_pose, dict):
            raise ValueError('Reference poses must be dictionaries')
        keys = ('x_m', 'y_m', 'yaw_rad')
        return cls.from_correspondence(*(current_odom_pose.get(k) for k in keys),
                                       *(known_map_start_pose.get(k) for k in keys))


def _sample(snapshot, source, freshness_s):
    """Check source timestamps against the supplied snapshot time, never GUI time."""
    if not isinstance(snapshot, dict):
        raise ValueError('invalid_snapshot')
    now = snapshot.get('captured_monotonic_ns')
    if not _finite(now) or now < 0 or not _text(snapshot.get('boot_id')):
        raise ValueError('missing_snapshot_time_or_boot')
    modalities = snapshot.get('modalities')
    mod = modalities.get(source) if isinstance(modalities, dict) else None
    if not isinstance(mod, dict) or mod.get('valid') is not True or mod.get('fresh') is not True:
        raise ValueError('source_missing_invalid_or_stale')
    data = mod.get('data')
    if not isinstance(data, dict) or data.get('online') is not True or data.get('valid') is not True:
        raise ValueError('raw_source_offline_or_invalid')
    identity = {k: data.get(k) for k in ('boot_id', 'session_id', 'calibration_id')}
    if (not all(_text(v) for v in identity.values()) or identity['boot_id'] != snapshot['boot_id']
            or mod.get('identity') != identity):
        raise ValueError('source_identity_mismatch')
    stamp, receipt = data.get('sample_time_s'), mod.get('source_stamp_ns')
    if (not _finite(stamp) or stamp < 0 or not _finite(receipt) or receipt < 0
            or not 0 <= now/1e9-stamp <= freshness_s
            or not 0 <= (now-receipt)/1e9 <= freshness_s):
        raise ValueError('stale_or_future_source_sample')
    if not _finite(mod.get('sample_time_s')) or mod['sample_time_s'] != stamp:
        raise ValueError('source_sample_timestamp_mismatch')
    config = data.get('config')
    if (not isinstance(config, dict) or not _text(config.get('frame_id'))
            or not _text(config.get('child_frame_id'))):
        raise ValueError('missing_odom_frame')
    frame, child = config['frame_id'], config['child_frame_id']
    values = {k: data.get(k) for k in ('x_m', 'y_m', 'yaw_rad', 'path_m')}
    if not all(_finite(v) for v in values.values()) or values['path_m'] < 0:
        raise ValueError('invalid_pose_or_source_path')
    gap, coverage = data.get('gap_count'), data.get('coverage_complete')
    if (type(gap) is not int or gap < 0 or type(coverage) is not bool
            or mod.get('gap_count') != gap or mod.get('coverage_complete') is not coverage):
        raise ValueError('invalid_or_inconsistent_coverage')
    if source == 'wheel_odometry':
        pose = snapshot.get('base_pose')
        if (not isinstance(pose, dict) or pose.get('valid') is not True
                or pose.get('source') != source or pose.get('identity') != identity
                or pose.get('frame') != frame or pose.get('child_frame') != child
                or not _finite(pose.get('source_stamp_ns'))
                or abs(pose['source_stamp_ns']-stamp*1e9) > 1
                or pose.get('gap_count') != gap or pose.get('coverage_complete') is not coverage):
            raise ValueError('base_pose_source_mismatch')
        xyz, yaw = pose.get('xyz'), pose.get('yaw_rad')
        if (not isinstance(xyz, list) or len(xyz) != 3 or not all(_finite(v) for v in xyz)
                or not _finite(yaw) or abs(xyz[0]-values['x_m']) > 1e-9
                or abs(xyz[1]-values['y_m']) > 1e-9 or abs(_angle(yaw-values['yaw_rad'])) > 1e-9):
            raise ValueError('base_pose_value_mismatch')
    extra = ()
    if source == 'wheel_imu_odometry':
        ids = data.get('source_ids')
        epoch = data.get('alignment_epoch')
        if not isinstance(ids, dict) or type(epoch) is not int or epoch < 0:
            raise ValueError('missing_fusion_source_identity')
        upstream = []
        for name in ('wheel', 'imu'):
            row = ids.get(name)
            if (not isinstance(row, dict) or not all(_text(row.get(k)) for k in identity)
                    or row.get('boot_id') != identity['boot_id']):
                raise ValueError('invalid_fusion_source_identity')
            upstream.extend(row[k] for k in identity)
        extra = (*upstream, epoch)
    values.update(identity=identity, frame=frame, child_frame=child, sample_time_s=stamp,
                  source_stamp_ns=receipt, gap_count=gap, coverage_complete=coverage,
                  continuity=(*identity.values(), frame, child, *extra))
    for key in ('vx_m_s', 'vy_m_s', 'wz_rad_s'):
        values[key] = data.get(key) if _finite(data.get(key)) else None
    return values


class OdometryTrail:
    """Accumulate measured poses, splitting every discontinuity without bridging.

    Coverage false is latched in the upstream odometer after a gap. It does not
    make all later fresh poses unusable: changes in gap count/coverage split
    the trace, and subsequent local segments retain the incomplete-history flag.
    Stale, invalid and reversed-time samples are not appended. Repeated source
    timestamps never add points or distance, even when the GUI updates faster.
    """
    def __init__(self, max_points=1200, source='wheel_odometry', *, freshness_s=.5,
                 max_sample_gap_s=1.0):
        if type(max_points) is not int or not 2 <= max_points <= 2000:
            raise ValueError('max_points must be an integer from 2 to 2000')
        if source not in ('wheel_odometry', 'wheel_imu_odometry'):
            raise ValueError('Unsupported odometry source')
        if (not _finite(freshness_s) or not 0 < freshness_s <= 2
                or not _finite(max_sample_gap_s) or not 0 < max_sample_gap_s <= 10):
            raise ValueError('Invalid source freshness or observation gap limit')
        self.max_points, self.source = max_points, source
        self.freshness_s, self.max_sample_gap_s = freshness_s, max_sample_gap_s
        self._points = deque(maxlen=max_points)
        self._metadata = {}
        self._segment_id = 0
        self._last = self._current = None
        self._connected = False
        self._pending = 'start'
        self._gap_count = 0
        self._reason = 'no_samples'
        self._duplicate = False

    def _disconnect(self, reason):
        if self._connected:
            self._gap_count += 1
            self._pending = reason
        elif self._last is None:
            self._pending = reason
        self._connected = False

    def _invalid(self, reason):
        self._disconnect(reason)
        self._current, self._reason, self._duplicate = None, reason, False
        return self.summary()

    def update(self, snapshot):
        try:
            sample = _sample(snapshot, self.source, self.freshness_s)
        except (ValueError, TypeError, OverflowError) as exc:
            return self._invalid(str(exc))
        previous = self._last
        same = previous is not None and sample['continuity'] == previous['continuity']
        self._duplicate = False
        if previous is not None and not same:
            self._disconnect('source_identity_or_frame_changed')
        if same:
            dt = sample['sample_time_s']-previous['sample_time_s']
            if dt < 0:
                return self._invalid('source_time_reversed')
            if sample['path_m'] < previous['path_m']-1e-9:
                return self._invalid('source_path_reversed')
            if (sample['gap_count'] != previous['gap_count']
                    or sample['coverage_complete'] is not previous['coverage_complete']):
                self._disconnect('source_coverage_gap')
            if dt == 0:
                keys = ('x_m', 'y_m', 'yaw_rad', 'path_m', 'vx_m_s', 'vy_m_s', 'wz_rad_s')
                if any(sample[k] != previous[k] for k in keys):
                    return self._invalid('same_timestamp_changed_sample')
                self._current, self._reason, self._duplicate = sample, 'duplicate_source_sample', True
                return self.summary()
            if dt > self.max_sample_gap_s:
                self._disconnect('observation_time_gap')
            distance = math.hypot(sample['x_m']-previous['x_m'], sample['y_m']-previous['y_m'])
            if not _finite(distance):
                return self._invalid('nonfinite_pose_delta')
        if not self._connected:
            self._segment_id += 1
            self._metadata[self._segment_id] = dict(segment_id=self._segment_id,
                source=self.source, identity=copy.deepcopy(sample['identity']), frame=sample['frame'],
                child_frame=sample['child_frame'], break_reason=self._pending,
                coverage_complete=sample['coverage_complete'], source_gap_count=sample['gap_count'])
            self._connected, self._pending = True, None
        self._points.append(dict(segment_id=self._segment_id,
            **{k: sample[k] for k in ('x_m', 'y_m', 'yaw_rad', 'sample_time_s')}))
        retained_ids = {p['segment_id'] for p in self._points}
        self._metadata = {k: v for k, v in self._metadata.items() if k in retained_ids}
        self._last = self._current = sample
        self._reason = 'ok' if sample['coverage_complete'] else 'ok_local_segment_history_incomplete'
        return self.summary()

    push = update

    def segments(self):
        result = []
        for point in self._points:
            if not result or result[-1]['segment_id'] != point['segment_id']:
                result.append(dict(copy.deepcopy(self._metadata[point['segment_id']]), points=[]))
            result[-1]['points'].append({k: v for k, v in point.items() if k != 'segment_id'})
        return result

    def summary(self):
        segments = self.segments()
        length = 0.
        for segment in segments:
            points = segment['points']
            length += sum(math.hypot(b['x_m']-a['x_m'], b['y_m']-a['y_m'])
                          for a, b in zip(points, points[1:]))
        current = None if self._current is None else {
            k: copy.deepcopy(v) for k, v in self._current.items() if k != 'continuity'}
        return dict(source=self.source, valid=current is not None, reason=self._reason,
            current=current, **{k: current[k] if current else None for k in ('x_m', 'y_m', 'yaw_rad', 'path_m')},
            source_path_m=current['path_m'] if current else None,
            trace_path_m=length, trace_path_scope='retained_connected_XY_chords',
            path_scope='source_session_accumulated_path', gap_count=self._gap_count,
            source_gap_count=current['gap_count'] if current else None,
            coverage_complete=current['coverage_complete'] if current else False,
            trace_paused=not self._connected, duplicate_source_sample=self._duplicate,
            point_count=len(self._points), max_points=self.max_points, segments=segments,
            world_localized=False, estimate_is_ground_truth=False,
            source_time_used=True, gui_time_integrated=False)
