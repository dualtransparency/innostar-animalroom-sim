#!/usr/bin/env python3
"""Offline wheel-odometry trial summaries and external ground measurements.

Wheel feedback estimates are not ground truth. Planned displacement is used
only for comparison; calibration fits external start-body-frame measurements.
No ROS, CAN, process control or driver-configuration API exists in this module.
"""
import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path


MAX_GAP_S = .25
IDENTITY_FIELDS = ('boot_id', 'session_id', 'calibration_id')
NUMERIC_FIELDS = ('monotonic_s', 'sample_time_s', 'x_m', 'y_m', 'yaw_rad',
                  'path_m', 'vx_m_s', 'vy_m_s', 'wz_rad_s', 'residual_rms_m_s')
FRAME = 'trial_start_body'


def _finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _number(value, name):
    if not _finite(value):
        raise ValueError(name+' must be a finite number')
    return float(value)


def _text(value, name):
    if not isinstance(value, str) or not value.strip():
        raise ValueError(name+' must be a nonempty string')
    return value


def summarize_trial(request_id, direction, plan_target, odom_samples):
    """Compare a planned [dx, dy, dyaw] with feedback-only odometry samples.

    Inputs remain in arrival order: a clock reset or reordered sample is an
    invalid trial, not repaired by sorting. Repeated integration timestamps are
    allowed only for an unchanged pose/path. Historical coverage loss before
    this trial is irrelevant; any in-trial gap-counter change invalidates it.
    Invalid data returns quality.valid=False, never a purported ground result.
    """
    _text(request_id, 'request_id')
    if direction not in ('up', 'down', 'left', 'right'):
        raise ValueError('direction must be up/down/left/right')
    if not isinstance(plan_target, (list, tuple)) or len(plan_target) != 3:
        raise ValueError('plan_target must be [dx_m, dy_m, dyaw_rad]')
    target = [_number(v, 'plan_target') for v in plan_target]
    samples, reasons = list(odom_samples), []

    def fail(reason):
        if reason not in reasons:
            reasons.append(reason)

    result = dict(schema_version=1, request_id=request_id, direction=direction,
                  frame=FRAME, plan_target=target, estimated=None, command_error=None,
                  **{key: None for key in IDENTITY_FIELDS})
    usable, times, residuals = [], [], []
    identity_ok = True
    if not samples:
        fail('no_samples')
    first = samples[0] if samples and isinstance(samples[0], dict) else {}
    for key in IDENTITY_FIELDS:
        value = first.get(key)
        if not isinstance(value, str) or not value:
            identity_ok = False
            fail('missing_'+key)
        result[key] = value if isinstance(value, str) else None
    gap_counts = []
    for index, sample in enumerate(samples):
        if not isinstance(sample, dict):
            fail('malformed_sample')
            continue
        for key in IDENTITY_FIELDS:
            if sample.get(key) != result[key]:
                identity_ok = False
                fail('changed_'+key)
        if sample.get('valid') is not True:
            fail('invalid_feedback')
            if isinstance(sample.get('reason'), str) and sample['reason']:
                fail('feedback_reason:'+sample['reason'])
        count = sample.get('gap_count')
        if not isinstance(count, int) or isinstance(count, bool) or count < 0:
            fail('invalid_gap_count')
        else:
            gap_counts.append(count)
        if not all(_finite(sample.get(key)) for key in NUMERIC_FIELDS):
            fail('nonfinite_or_missing_sample_field')
            continue
        stamp = sample['sample_time_s']
        age = sample['monotonic_s']-stamp
        if not 0 <= age <= MAX_GAP_S:
            fail('stale_or_future_sample')
        if sample['path_m'] < 0 or sample['residual_rms_m_s'] < 0:
            fail('negative_path_or_residual')
        if usable:
            previous = usable[-1][1]
            delta = stamp-previous['sample_time_s']
            if delta < 0:
                fail('sample_time_reversed')
            elif delta > MAX_GAP_S+1e-12:
                fail('sample_gap_exceeded')
            elif delta == 0 and any(sample[key] != previous[key]
                                   for key in ('x_m', 'y_m', 'yaw_rad', 'path_m')):
                fail('changed_pose_at_same_sample_time')
            if sample['path_m'] < previous['path_m']-1e-9:
                fail('path_counter_decreased')
            if sample['monotonic_s'] < previous['monotonic_s']:
                fail('publication_time_reversed')
        usable.append((index, sample))
        times.append(stamp)
        residuals.append(sample['residual_rms_m_s'])
    if gap_counts and any(value != gap_counts[0] for value in gap_counts):
        fail('gap_count_changed')
    if len(set(times)) < 2:
        fail('insufficient_distinct_samples')
    if (identity_ok and len(usable) >= 2 and usable[0][0] == 0
            and usable[-1][0] == len(samples)-1):
        start, end = usable[0][1], usable[-1][1]
        dx, dy = end['x_m']-start['x_m'], end['y_m']-start['y_m']
        c, s = math.cos(start['yaw_rad']), math.sin(start['yaw_rad'])
        estimate = dict(dx_m=c*dx+s*dy, dy_m=-s*dx+c*dy,
                        dyaw_rad=end['yaw_rad']-start['yaw_rad'],
                        path_m=end['path_m']-start['path_m'])
        result['estimated'] = estimate
        error = dict(dx_m=estimate['dx_m']-target[0], dy_m=estimate['dy_m']-target[1],
                     dyaw_rad=estimate['dyaw_rad']-target[2])
        error['translation_norm_m'] = math.hypot(error['dx_m'], error['dy_m'])
        result['command_error'] = error
    gaps = [b-a for a, b in zip(times, times[1:])]
    result.update(sample_start_time_s=times[0] if times else None,
                  sample_end_time_s=times[-1] if times else None,
                  quality=dict(valid=not reasons, reasons=reasons, sample_count=len(samples),
                               distinct_sample_count=len(set(times)),
                               max_sample_gap_s=max(gaps, default=0.),
                               gap_count_start=gap_counts[0] if gap_counts else None,
                               gap_count_end=gap_counts[-1] if gap_counts else None,
                               max_residual_rms_m_s=max(residuals, default=None)),
                  estimate_is_ground_truth=False)
    return result


def ground_from_markers(front_dx, front_dy, rear_dx, rear_dy, baseline_m):
    """Ground displacement from symmetric front/rear marks on the body x axis.

    Measure each mark's displacement from its own start point, expressed in
    the initial body frame (forward +x, left +y). baseline_m is their initial
    front-to-rear distance. Yaw is the principal angle; a full turn cannot be
    recovered from two final marker positions alone.
    """
    fx, fy, rx, ry, baseline = [_number(v, 'marker measurement') for v in
                               (front_dx, front_dy, rear_dx, rear_dy, baseline_m)]
    if baseline <= 0:
        raise ValueError('baseline_m must be positive')
    final_dx, final_dy = baseline+fx-rx, fy-ry
    length = math.hypot(final_dx, final_dy)
    if length < 1e-9:
        raise ValueError('Coincident final markers cannot determine orientation')
    return dict(frame=FRAME, dx_m=(fx+rx)/2, dy_m=(fy+ry)/2,
                dyaw_rad=math.atan2(final_dy, final_dx),
                rigid_length_error_m=length-baseline, baseline_m=baseline,
                final_marker_distance_m=length, yaw_is_principal_angle=True)


def ground_measurement(trial, dx_m, dy_m, *, dyaw_rad=None, measurement_source):
    """Bind a human/external ground measurement to one immutable trial identity."""
    record = dict(kind='external_ground_displacement', frame=FRAME,
                  request_id=_text(trial.get('request_id'), 'request_id'),
                  dx_m=_number(dx_m, 'dx_m'), dy_m=_number(dy_m, 'dy_m'),
                  measurement_source=_text(measurement_source, 'measurement_source'),
                  measured_at_utc=datetime.now(timezone.utc).isoformat())
    for key in IDENTITY_FIELDS:
        record[key] = _text(trial.get(key), key)
    if dyaw_rad is not None:
        record['dyaw_rad'] = _number(dyaw_rad, 'dyaw_rad')
    return record


def append_measurement(path, measurement, *, replace=False):
    """Atomically append one external measurement; duplicate IDs need explicit replace."""
    path = Path(path)
    document = json.loads(path.read_text()) if path.exists() else dict(schema_version=1, measurements=[])
    if not isinstance(document, dict) or not isinstance(document.get('measurements'), list):
        raise ValueError('Invalid measurements document')
    records = document['measurements']
    matched = [r for r in records if r.get('request_id') == measurement['request_id']]
    if matched and not replace:
        raise ValueError('Measurement already exists; use explicit replace to correct it')
    document['measurements'] = [r for r in records if r.get('request_id') != measurement['request_id']]+[measurement]
    temporary = path.with_name(path.name+'.tmp')
    temporary.write_text(json.dumps(document, indent=2, allow_nan=False)+'\n')
    temporary.replace(path)
    return document


def fit_ground_calibration(trials, measurements, holdout_ids):
    """Fit one global translation scale using >=3 train and >=2 holdout trials.

    The fitted multiplier is relative to the trial's source calibration; an
    existing absolute translation_scale must be multiplied by it, not replaced.
    No plan value enters this fit. Pose/sign/shear/per-wheel/yaw parameters are
    not identifiable here and are not changed. Returns a candidate plus raw and
    corrected residuals on a disjoint, preselected holdout set; never applies it.
    """
    if isinstance(measurements, dict):
        measurements = measurements.get('measurements', [])
    by_id = {}
    for trial in trials:
        key = _text(trial.get('request_id'), 'request_id')
        if key in by_id:
            raise ValueError('Duplicate trial request_id: '+key)
        by_id[key] = trial
    holdout_ids = list(holdout_ids)
    if len(set(holdout_ids)) != len(holdout_ids):
        raise ValueError('Duplicate holdout request_id')
    pairs, seen, calibration_ids = [], set(), set()
    for measurement in measurements:
        key = _text(measurement.get('request_id'), 'measurement request_id')
        if key in seen:
            raise ValueError('Duplicate ground measurement: '+key)
        seen.add(key)
        if key not in by_id:
            raise ValueError('Ground measurement has no matching trial: '+key)
        trial = by_id[key]
        if (measurement.get('kind') != 'external_ground_displacement'
                or measurement.get('frame') != FRAME or trial.get('frame') != FRAME):
            raise ValueError('Explicit external ground measurement in trial_start_body frame required')
        _text(measurement.get('measurement_source'), 'measurement_source')
        if trial.get('quality', {}).get('valid') is not True:
            raise ValueError('Invalid odometry trial cannot calibrate: '+key)
        for field in IDENTITY_FIELDS:
            _text(trial.get(field), field)
            if measurement.get(field) != trial[field]:
                raise ValueError('Measurement/trial identity mismatch: '+field)
        calibration_ids.add(trial['calibration_id'])
        estimate = trial.get('estimated') or {}
        raw = [_number(estimate.get(field), 'estimated '+field) for field in ('dx_m', 'dy_m')]
        ground = [_number(measurement.get(field), 'ground '+field) for field in ('dx_m', 'dy_m')]
        if math.hypot(*raw) <= 1e-6 or math.hypot(*ground) <= 1e-6:
            raise ValueError('Nonzero displacement required for scale qualification: '+key)
        pairs.append(dict(request_id=key, direction=trial['direction'], raw=raw, ground=ground,
                          holdout=key in holdout_ids))
    if len(calibration_ids) != 1:
        raise ValueError('Fit must use one unchanged source calibration_id')
    if not set(holdout_ids) <= seen:
        raise ValueError('Holdout IDs must have both trial and external measurement')
    train, holdout = [p for p in pairs if not p['holdout']], [p for p in pairs if p['holdout']]
    if len(train) < 3 or len(holdout) < 2:
        raise ValueError('At least 3 training and 2 independent holdout trials required')
    denominator = sum(sum(x*x for x in p['raw']) for p in train)
    scale = sum(sum(x*y for x, y in zip(p['raw'], p['ground'])) for p in train)/denominator
    if not math.isfinite(scale) or scale <= 0:
        raise ValueError('Ground data implies invalid scale; inspect frame/sign/mapping')

    def metrics(rows):
        details = []
        for row in rows:
            raw_error = [x-y for x, y in zip(row['raw'], row['ground'])]
            corrected_error = [scale*x-y for x, y in zip(row['raw'], row['ground'])]
            details.append(dict(request_id=row['request_id'], direction=row['direction'],
                                raw_estimate_m=list(row['raw']), ground_m=list(row['ground']),
                                raw_residual_m=raw_error, corrected_residual_m=corrected_error,
                                raw_error_m=math.hypot(*raw_error),
                                corrected_error_m=math.hypot(*corrected_error)))
        return dict(count=len(details),
                    raw_rmse_m=math.sqrt(sum(r['raw_error_m']**2 for r in details)/len(details)),
                    corrected_rmse_m=math.sqrt(sum(r['corrected_error_m']**2 for r in details)/len(details)),
                    max_corrected_error_m=max(r['corrected_error_m'] for r in details),
                    directions=sorted({r['direction'] for r in details}), residuals=details)
    training, validation = metrics(train), metrics(holdout)
    return dict(schema_version=1, status='candidate_only', model='global_translation_scale',
                source_calibration_id=next(iter(calibration_ids)), translation_scale=scale,
                scale_multiplier=scale,
                training=training, holdout=validation,
                holdout_improved=validation['corrected_rmse_m'] < validation['raw_rmse_m'],
                yaw_calibration='not_fitted', plan_used_for_fit=False, configuration_written=False,
                unmeasured_trial_ids=sorted(set(by_id)-seen),
                limitations=['Wheel odometry remains susceptible to slip and unobserved motion.',
                             'Residuals do not establish a safety bound or an acceptance threshold.',
                             'Scale does not correct steering offsets, yaw, sign or per-wheel geometry.'])


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    measure = sub.add_parser('measure', help='Append an external measurement of one completed trial')
    measure.add_argument('trial_json', type=Path)
    measure.add_argument('--dx-m', type=float, required=True, help='Ground displacement: forward positive')
    measure.add_argument('--dy-m', type=float, required=True, help='Ground displacement: left positive')
    measure.add_argument('--dyaw-rad', type=float)
    measure.add_argument('--source', required=True, help='External measurement method, e.g. tape/floor marks')
    measure.add_argument('--measurements', type=Path, default=Path('measurements.json'))
    measure.add_argument('--replace', action='store_true')
    fit = sub.add_parser('fit', help='Report candidate scale without changing driver configuration')
    fit.add_argument('trials', type=Path, nargs='+')
    fit.add_argument('--measurements', type=Path, required=True)
    fit.add_argument('--holdout', nargs='+', required=True, help='Preselected independent request IDs')
    args = parser.parse_args(argv)
    if args.command == 'measure':
        trial = json.loads(args.trial_json.read_text())
        result = ground_measurement(trial, args.dx_m, args.dy_m, dyaw_rad=args.dyaw_rad,
                                    measurement_source=args.source)
        append_measurement(args.measurements, result, replace=args.replace)
    else:
        result = fit_ground_calibration([json.loads(p.read_text()) for p in args.trials],
                                        json.loads(args.measurements.read_text()), args.holdout)
    print(json.dumps(result, indent=2, allow_nan=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
