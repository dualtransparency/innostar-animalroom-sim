#!/usr/bin/env python3
"""Record existing JSON telemetry only; no ROS, CAN, device or motion interface."""
import argparse
import datetime
import json
import math
from pathlib import Path
import time

ROOT = Path(__file__).resolve().parents[1]
SOURCES = {
    'wheel': 'wheel_odometry.json',
    'fused': 'wheel_imu_odometry.json',
    'imu': 'zed_imu.json',
}
FIELDS = (
    'boot_id', 'session_id', 'calibration_id', 'sequence', 'sample_time_s',
    'monotonic_s', 'valid', 'reason', 'gap_count', 'coverage_complete',
    'x_m', 'y_m', 'yaw_rad', 'path_m', 'vx_m_s', 'vy_m_s', 'wz_rad_s',
    'vertical_wz_rad_s', 'gyro_bias_rad_s', 'bias_revision', 'bias_event_id',
    'imu_temperature_c', 'bias_ready', 'bias_maintenance',
    'raw_valid', 'startup_gyro_bias_rad_s', 'vertical_wz_raw_rad_s',
    'vertical_wz_startup_bias_rad_s', 'yaw_startup_bias_rad', 'yaw_raw_rad',
)


def finite(value):
    try:
        return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)
    except OverflowError:
        return False


def read_document(path):
    def reject_constant(value):
        raise ValueError('nonfinite JSON constant: '+value)
    def parse_float(value):
        number = float(value)
        if not finite(number):
            raise ValueError('nonfinite JSON number: '+value)
        return number
    try:
        # Python's default decoder accepts NaN/Infinity, but the recording
        # format deliberately does not. A malformed source is an invalid
        # observation, not a reason to silently truncate the whole capture.
        value = json.loads(Path(path).read_text(), parse_constant=reject_constant, parse_float=parse_float)
        return value if isinstance(value, dict) else {}
    except (OSError, ValueError):
        return {}


def summarize(rows, *, boot_id, expected=None, complete_window=True):
    """Use only a continuous, current-session interval; never bridge invalid data."""
    if not rows:
        raise ValueError('no observations')
    if expected is not None and (
            set(expected) != {'dx_m', 'dy_m', 'yaw_rad', 'path_m'}
            or not all(finite(x) for x in expected.values())
            or expected['path_m'] < 0):
        raise ValueError('invalid expected displacement/path')
    report = dict(
        schema_version=1, read_only=True, hardware_commands_sent=False,
        estimate_is_ground_truth=False, boot_id=boot_id,
        row_count=len(rows), expected_relative_to_start=expected,
        complete_window=complete_window, action_completion_verified=False,
        estimate_scope='observed source sample interval; each source has its own endpoints',
        sources={},
    )
    for name in SOURCES:
        reasons, accepted = set(), []
        first_identity = previous = initial_gap = None
        previous_host = None
        for row in rows:
            d, host = row.get('sources', {}).get(name, {}), row.get('host_monotonic_s')
            if not finite(host):
                reasons.add('invalid_host_time')
                continue
            if previous_host is not None and not 0 < host-previous_host <= .25:
                reasons.add('recorder_time_gap_or_reversal')
            previous_host = host
            if d.get('valid') is not True:
                reasons.add('invalid_or_missing_source')
                continue
            if d.get('boot_id') != boot_id:
                reasons.add('wrong_boot')
                continue
            stamp, pub = d.get('sample_time_s'), d.get('monotonic_s')
            if not finite(stamp) or not finite(pub) or not 0 <= stamp <= pub <= host or host-stamp > .25 or host-pub > .25:
                reasons.add('stale_or_invalid_source_time')
                continue
            keys = ('yaw_rad',) if name == 'imu' else ('x_m', 'y_m', 'yaw_rad', 'path_m', 'vx_m_s', 'vy_m_s', 'wz_rad_s')
            if any(not finite(d.get(k)) for k in keys):
                reasons.add('invalid_numeric_fields')
                continue
            if name == 'imu' and d.get('bias_ready') is not True:
                reasons.add('imu_bias_not_ready')
                continue
            identity = tuple(d.get(k) for k in ('boot_id', 'session_id', 'calibration_id'))
            if not all(isinstance(v, str) and v for v in identity):
                reasons.add('missing_source_identity')
                continue
            if first_identity is None:
                first_identity, initial_gap = identity, d.get('gap_count')
            if identity != first_identity:
                reasons.add('source_identity_changed')
                continue
            if (not isinstance(d.get('gap_count'), int) or isinstance(d['gap_count'], bool)
                    or d['gap_count'] < 0):
                reasons.add('invalid_gap_count')
                continue
            if name != 'imu' and d['path_m'] < 0:
                reasons.add('negative_path_counter')
                continue
            if d['gap_count'] != initial_gap:
                reasons.add('source_gap_count_changed')
            if previous is not None:
                dt = stamp-previous['sample_time_s']
                if dt == 0:
                    if any(d.get(k) != previous.get(k) for k in keys):
                        reasons.add('changed_at_same_timestamp')
                    continue
                if not 0 < dt <= .25:
                    reasons.add('source_sample_gap_or_reversal')
                if name != 'imu' and d['path_m'] < previous['path_m']-1e-9:
                    reasons.add('path_counter_reversed')
            accepted.append(d)
            previous = d
        item = dict(valid=False, reasons=sorted(reasons), distinct_samples=len(accepted),
                    identity=first_identity, estimate=None)
        if len(accepted) < 2:
            reasons.add('insufficient_distinct_samples')
        if accepted:
            first, last = accepted[0], accepted[-1]
            item['source_coverage_complete_at_start'] = first.get('coverage_complete')
            item['source_coverage_complete_at_end'] = last.get('coverage_complete')
            item['sample_duration_s'] = last['sample_time_s']-first['sample_time_s']
            item['sample_start_s'], item['sample_end_s'] = first['sample_time_s'], last['sample_time_s']
            item['bias_revision_start_end'] = [first.get('bias_revision'), last.get('bias_revision')]
        if len(accepted) >= 2 and not reasons:
            estimate = dict(yaw_rad=last['yaw_rad']-first['yaw_rad'])
            estimate['yaw_deg'] = math.degrees(estimate['yaw_rad'])
            if name == 'imu':
                estimate['effective_delta_deg'] = estimate['yaw_deg']
                for field, output in (('yaw_startup_bias_rad', 'startup_bias_only_delta_deg'),
                                      ('yaw_raw_rad', 'raw_delta_deg')):
                    estimate[output] = (math.degrees(last[field]-first[field])
                                        if finite(first.get(field)) and finite(last.get(field)) else None)
            if name != 'imu':
                dx, dy = last['x_m']-first['x_m'], last['y_m']-first['y_m']
                c, s = math.cos(first['yaw_rad']), math.sin(first['yaw_rad'])
                estimate.update(dx_m=c*dx+s*dy, dy_m=-s*dx+c*dy,
                                path_m=last['path_m']-first['path_m'],
                                net_displacement_m=math.hypot(dx, dy))
                item['stationary_start_end'] = [
                    math.hypot(d['vx_m_s'], d['vy_m_s']) <= .003 and abs(d['wz_rad_s']) <= .01
                    for d in (first, last)]
            item.update(valid=True, estimate=estimate)
            if expected is not None and complete_window:
                error = dict(yaw_error_deg=math.degrees(estimate['yaw_rad']-expected['yaw_rad']))
                if name != 'imu':
                    ex, ey = estimate['dx_m']-expected['dx_m'], estimate['dy_m']-expected['dy_m']
                    length = math.hypot(expected['dx_m'], expected['dy_m'])
                    error.update(dx_error_m=ex, dy_error_m=ey, endpoint_error_m=math.hypot(ex, ey),
                                 path_error_m=estimate['path_m']-expected['path_m'],
                                 endpoint_cross_track_m=(
                                     (-expected['dy_m']*ex+expected['dx_m']*ey)/length if length > 1e-9 else None))
                item['error_against_plan_not_ground_truth'] = error
            elif expected is not None:
                item['expected_comparison_unavailable_reason'] = 'recording_window_incomplete'
        item['reasons'] = sorted(reasons)
        report['sources'][name] = item
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration-s', type=float, default=30.)
    parser.add_argument('--label', default='passive_observation')
    parser.add_argument('--telemetry-dir', type=Path, default=Path('/run/svtrobo-telemetry'))
    parser.add_argument('--log-root', type=Path, default=ROOT/'log/planar_observations')
    parser.add_argument('--expected-dx-m', type=float)
    parser.add_argument('--expected-dy-m', type=float)
    parser.add_argument('--expected-yaw-deg', type=float)
    parser.add_argument('--expected-path-m', type=float)
    args = parser.parse_args(argv)
    if not finite(args.duration_s) or not .2 <= args.duration_s <= 120:
        parser.error('duration must be 0.2..120 seconds')
    values = [args.expected_dx_m, args.expected_dy_m, args.expected_yaw_deg, args.expected_path_m]
    expected = None
    if any(v is not None for v in values):
        if not all(finite(v) for v in values) or args.expected_path_m < 0:
            parser.error('supply all four finite expected values; path must be nonnegative')
        expected = dict(dx_m=args.expected_dx_m, dy_m=args.expected_dy_m,
                        yaw_rad=math.radians(args.expected_yaw_deg), path_m=args.expected_path_m)
    folder = args.log_root/datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    folder.mkdir(parents=True, exist_ok=False)
    boot = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    metadata = dict(boot_id=boot, label=args.label, duration_requested_s=args.duration_s,
                    expected=expected, read_only=True, telemetry_dir=str(args.telemetry_dir))
    (folder/'metadata.json').write_text(json.dumps(metadata, ensure_ascii=False, indent=2)+'\n')
    print('READ ONLY: recording existing files; no robot action is triggered. '+str(folder), flush=True)
    started = time.monotonic()
    rows, end = [], started+args.duration_s
    interrupted, completed, recording_exception = False, False, None
    try:
        with (folder/'samples.jsonl').open('w', buffering=1) as stream:
            while time.monotonic() < end:
                sources = {name:read_document(args.telemetry_dir/filename) for name, filename in SOURCES.items()}
                control = read_document('/run/svtrobo-control/svtrobo-social-input.json')
                row = dict(host_monotonic_s=time.monotonic(),
                           sources={name:{k:v[k] for k in FIELDS if k in v} for name,v in sources.items()},
                           control={k:control.get(k) for k in ('boot_id', 'monotonic_s', 'armed', 'active', 'request_id', 'sent_twist')})
                stream.write(json.dumps(row, ensure_ascii=False, allow_nan=False)+'\n')
                rows.append(row)
                time.sleep(.05)
        completed = True
    except KeyboardInterrupt:
        interrupted = True
    except Exception as error:
        recording_exception = error
    finally:
        finished = time.monotonic()
        complete_window = bool(completed and not interrupted and recording_exception is None and rows
                               and rows[0]['host_monotonic_s']-started <= .25
                               and finished-rows[-1]['host_monotonic_s'] <= .25)
        report = (summarize(rows, boot_id=boot, expected=expected, complete_window=complete_window)
                  if rows else dict(sources={}, row_count=0, action_completion_verified=False))
        report.update(label=args.label, interrupted=interrupted, complete_window=complete_window,
                      error=(None if recording_exception is None else
                             type(recording_exception).__name__+': '+str(recording_exception)),
                      duration_requested_s=args.duration_s,
                      duration_observed_s=max(0., finished-started),
                      host_start_monotonic_s=started, host_end_monotonic_s=finished,
                      hardware_commands_sent=False)
        (folder/'report.json').write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
    print(json.dumps(dict(folder=str(folder), **report), ensure_ascii=False, indent=2))
    if recording_exception is not None:
        raise RuntimeError('Observation recording failed; partial report saved to '+str(folder)) from recording_exception


if __name__ == '__main__':
    main()
