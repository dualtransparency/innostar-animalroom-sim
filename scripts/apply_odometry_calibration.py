#!/usr/bin/env python3
"""Preview, or explicitly apply, an externally validated translation-only scale.

This tool writes only an odometry JSON configuration, its backup and a local
lock. It never edits params.yaml, commands a robot, or starts/stops a service.
After application the read-only odometry service needs an independent restart,
which creates a new session and calibration identity. Yaw is not calibrated.
"""
import argparse
import copy
from datetime import datetime, timezone
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import stat
import tempfile
import uuid

import social_session as ipc
from wheel_odometry import DEFAULT_CONFIG, DEFAULT_PARAMS, load_config


DIRECTIONS = {'up', 'down', 'left', 'right'}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def number(value, name):
    require(isinstance(value, (float, int)) and not isinstance(value, bool), name+' must be numeric')
    try:
        value = float(value)
    except OverflowError as exc:
        raise ValueError(name+' must be finite') from exc
    require(math.isfinite(value), name+' must be finite')
    return value


def finite_tree(value):
    if isinstance(value, dict):
        for item in value.values():
            finite_tree(item)
    elif isinstance(value, list):
        for item in value:
            finite_tree(item)
    elif isinstance(value, (int, float)) and not isinstance(value, bool):
        number(value, 'candidate numeric field')


def _pairs(pairs):
    result = {}
    for key, value in pairs:
        require(key not in result, 'Duplicate JSON key: '+key)
        result[key] = value
    return result


def document(data):
    def invalid_constant(value):
        raise ValueError('Nonfinite JSON constant: '+value)
    result = json.loads(data, object_pairs_hook=_pairs, parse_constant=invalid_constant)
    require(isinstance(result, dict), 'JSON document must be an object')
    finite_tree(result)
    return result


def vector(value, name):
    require(isinstance(value, list) and len(value) == 2, name+' must contain two coordinates')
    return [number(v, name) for v in value]


def close(actual, expected, name):
    require(math.isclose(number(actual, name), expected, rel_tol=1e-8, abs_tol=1e-10),
            name+' disagrees with its residual evidence')


def validate_metrics(metrics, name, minimum, multiplier):
    require(isinstance(metrics, dict), name+' metrics missing')
    rows = metrics.get('residuals')
    require(isinstance(rows, list) and len(rows) >= minimum, name+f' needs at least {minimum} trials')
    count = metrics.get('count')
    require(isinstance(count, int) and not isinstance(count, bool) and count == len(rows),
            name+' count does not match residuals')
    ids, directions, raw_errors, corrected_errors, pairs = set(), set(), [], [], []
    for row in rows:
        require(isinstance(row, dict), name+' residual must be an object')
        key, direction = row.get('request_id'), row.get('direction')
        require(isinstance(key, str) and bool(key.strip()) and key not in ids,
                name+' request IDs must be nonempty and unique')
        require(isinstance(direction, str) and direction in DIRECTIONS, name+' direction invalid')
        ids.add(key)
        directions.add(direction)
        raw = vector(row.get('raw_residual_m'), 'raw_residual_m')
        corrected = vector(row.get('corrected_residual_m'), 'corrected_residual_m')
        raw_error, corrected_error = math.hypot(*raw), math.hypot(*corrected)
        require(number(row.get('raw_error_m'), 'raw_error_m') >= 0
                and number(row.get('corrected_error_m'), 'corrected_error_m') >= 0,
                name+' error magnitudes cannot be negative')
        close(row.get('raw_error_m'), raw_error, name+' raw_error_m')
        close(row.get('corrected_error_m'), corrected_error, name+' corrected_error_m')
        observed = vector(row.get('raw_estimate_m'), 'raw_estimate_m')
        ground = vector(row.get('ground_m'), 'ground_m')
        require(math.hypot(*observed) > 1e-6 and math.hypot(*ground) > 1e-6,
                name+' needs nonzero observed and external-ground displacement')
        for i in range(2):
            close(raw[i], observed[i]-ground[i], name+' raw residual')
            close(corrected[i], multiplier*observed[i]-ground[i], name+' corrected residual')
        pairs.append((observed, ground))
        if 'raw' in row or 'ground' in row:
            observed, ground = vector(row.get('raw'), 'raw'), vector(row.get('ground'), 'ground')
            for i in range(2):
                close(raw[i], observed[i]-ground[i], name+' raw residual')
                close(corrected[i], multiplier*observed[i]-ground[i], name+' corrected residual')
        if multiplier == 1.:
            for a, b in zip(raw, corrected):
                close(a, b, name+' unchanged-scale residual')
        raw_errors.append(raw_error)
        corrected_errors.append(corrected_error)
    require(metrics.get('directions') == sorted(directions), name+' directions do not match trials')
    raw_rmse = math.hypot(*raw_errors)/math.sqrt(len(rows))
    corrected_rmse = math.hypot(*corrected_errors)/math.sqrt(len(rows))
    require(all(number(metrics.get(key), key) >= 0 for key in
                ('raw_rmse_m', 'corrected_rmse_m', 'max_corrected_error_m')),
            name+' summary error magnitudes cannot be negative')
    close(metrics.get('raw_rmse_m'), raw_rmse, name+' raw_rmse_m')
    close(metrics.get('corrected_rmse_m'), corrected_rmse, name+' corrected_rmse_m')
    close(metrics.get('max_corrected_error_m'), max(corrected_errors), name+' max_corrected_error_m')
    return dict(ids=ids, directions=directions, raw_rmse_m=raw_rmse,
                corrected_rmse_m=corrected_rmse, corrected_errors=corrected_errors, pairs=pairs)


def validate_candidate(candidate, current, max_holdout_error_m=.02):
    require(isinstance(candidate, dict), 'Candidate must be an object')
    finite_tree(candidate)
    threshold = number(max_holdout_error_m, 'max_holdout_error_m')
    require(.001 <= threshold <= .05, 'Holdout threshold must be between .001 and .05 m')
    require(candidate.get('model') == 'global_translation_scale', 'Only global_translation_scale is supported')
    require(candidate.get('status') == 'candidate_only', 'Expected candidate_only status')
    require(candidate.get('plan_used_for_fit') is False, 'Command plans cannot be calibration ground truth')
    require(candidate.get('configuration_written') is False, 'Candidate was already applied or lacks write provenance')
    require(candidate.get('yaw_calibration') == 'not_fitted', 'Yaw calibration is outside this tool')
    require(candidate.get('source_calibration_id') == current['calibration_id'],
            'Candidate source_calibration_id does not match current configuration hash')
    # Existing fit_ground_calibration calls its relative multiplier translation_scale.
    # New producers may use the unambiguous name; two supplied names must agree.
    multiplier = number(candidate.get('scale_multiplier', candidate.get('translation_scale')), 'scale_multiplier')
    if 'scale_multiplier' in candidate and 'translation_scale' in candidate:
        close(candidate['translation_scale'], multiplier, 'scale multiplier aliases')
    require(multiplier > 0, 'scale_multiplier must be positive')
    previous = number(current.get('translation_scale'), 'current translation_scale')
    effective = previous*multiplier
    require(math.isfinite(effective) and .5 <= effective <= 1.5, 'Effective translation_scale must be within .5..1.5')
    training = validate_metrics(candidate.get('training'), 'training', 3, multiplier)
    holdout = validate_metrics(candidate.get('holdout'), 'holdout', 2, multiplier)
    denominator = sum(x*x for observed, ground in training['pairs'] for x in observed)
    numerator = sum(x*y for observed, ground in training['pairs'] for x, y in zip(observed, ground))
    require(math.isfinite(denominator) and denominator > 1e-12 and math.isfinite(numerator),
            'Training raw/ground evidence cannot determine a finite scale')
    close(multiplier, numerator/denominator, 'training-only fitted scale')
    require(not training['ids'] & holdout['ids'], 'Training and holdout request IDs overlap')
    require(training['directions'] | holdout['directions'] == DIRECTIONS,
            'Training and holdout together must cover up/down/left/right')
    require(bool(training['directions'] & {'up', 'down'}) and bool(training['directions'] & {'left', 'right'}),
            'Training must cover both longitudinal and lateral axes')
    require(candidate.get('holdout_improved') is True
            and holdout['corrected_rmse_m'] < holdout['raw_rmse_m'], 'Independent holdout did not improve')
    require(all(error <= threshold+1e-12 for error in holdout['corrected_errors']),
            'An individual holdout error exceeds the permitted threshold')
    return dict(scale_multiplier=multiplier, previous_translation_scale=previous,
                effective_translation_scale=effective, max_holdout_error_m=threshold,
                source_calibration_id=current['calibration_id'])


def require_no_active_macro(input_path=None, output_path=None, *, boot_id=None):
    """Read IPC only; never attempt to cancel a macro or stop any hardware."""
    boot_id = ipc.BOOT if boot_id is None else boot_id
    for kind, path in (('input', ipc.INPUT if input_path is None else Path(input_path)),
                       ('output', ipc.OUTPUT if output_path is None else Path(output_path))):
        try:
            record = document(path.read_bytes())
        except FileNotFoundError:
            continue  # Offline configuration preparation does not require a service.
        require(isinstance(record.get('boot_id'), str), 'Macro state has no boot identity')
        if record['boot_id'] != boot_id:
            continue
        if kind == 'input':
            require(record.get('active') is False, 'Macro request is active or its state is unknown')
        else:
            require(record.get('phase') in ('finished', 'aborted') and record.get('stop_confirmed') is True,
                    'Macro is active or its stop has not been confirmed')


def apply_candidate(candidate_path, config_path=DEFAULT_CONFIG, params_path=DEFAULT_PARAMS, *,
                    apply=False, max_holdout_error_m=.02, input_path=None, output_path=None):
    candidate_path, config_path, params_path = (Path(p).resolve() for p in (candidate_path, config_path, params_path))
    require(len({candidate_path, config_path, params_path}) == 3, 'Candidate/config/params paths must be distinct')
    require(config_path.suffix.lower() == '.json', 'Only an odometry JSON configuration may be written')
    candidate_bytes, original_bytes, params_bytes = (p.read_bytes() for p in (candidate_path, config_path, params_path))
    candidate, original = document(candidate_bytes), document(original_bytes)
    current = load_config(config_path, params_path)
    details = validate_candidate(candidate, current, max_holdout_error_m)
    report = dict(details, status='preview', configuration_written=False, config_path=str(config_path),
                  candidate_path=str(candidate_path), candidate_sha256=hashlib.sha256(candidate_bytes).hexdigest(),
                  translation_only=True, yaw_calibrated=False, restart_read_only_odometry_required=True,
                  restart_performed=False, new_session_required=True,
                  note='Only translation scale is calibrated; independently restart read-only odometry to take effect.')
    if not apply:
        return report
    require_no_active_macro(input_path, output_path)
    updated = copy.deepcopy(original)
    updated.update(translation_scale=details['effective_translation_scale'], distance_calibrated=True,
                   calibration_evidence=dict(candidate_path=str(candidate_path),
                       candidate_sha256=report['candidate_sha256'], source_calibration_id=current['calibration_id'],
                       scale_multiplier=details['scale_multiplier'],
                       previous_translation_scale=details['previous_translation_scale'],
                       effective_translation_scale=details['effective_translation_scale'],
                       max_holdout_error_m=details['max_holdout_error_m'],
                       metrics_reference={'training': str(candidate_path)+'#/training',
                                          'holdout': str(candidate_path)+'#/holdout'},
                       metrics={key: copy.deepcopy(candidate[key]) for key in ('training', 'holdout')},
                       translation_only=True, yaw_calibrated=False,
                       applied_at_utc=datetime.now(timezone.utc).isoformat()))
    encoded = (json.dumps(updated, indent=2, ensure_ascii=False, allow_nan=False)+'\n').encode()
    lock_path = config_path.with_name('.'+config_path.name+'.apply.lock')
    temporary = None
    with lock_path.open('a+b') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        def unchanged():
            require(config_path.read_bytes() == original_bytes, 'Odometry config changed during review')
            require(params_path.read_bytes() == params_bytes, 'Driver params changed during review')
            require(candidate_path.read_bytes() == candidate_bytes, 'Candidate changed during review')
            require(load_config(config_path, params_path)['calibration_id'] == current['calibration_id'],
                    'Current calibration hash changed during review')
        unchanged()
        try:
            fd, name = tempfile.mkstemp(prefix='.'+config_path.name+'.apply.', suffix='.json', dir=config_path.parent)
            temporary = Path(name)
            with os.fdopen(fd, 'wb') as stream:
                os.fchmod(stream.fileno(), stat.S_IMODE(config_path.stat().st_mode))
                stream.write(encoded)
                stream.flush()
                os.fsync(stream.fileno())
            next_config = load_config(temporary, params_path)
            backup = config_path.with_name(config_path.name+'.backup.'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S')+'.'+uuid.uuid4().hex[:8])
            with backup.open('xb') as stream:
                os.fchmod(stream.fileno(), stat.S_IMODE(config_path.stat().st_mode))
                stream.write(original_bytes)
                stream.flush()
                os.fsync(stream.fileno())
            unchanged()
            require_no_active_macro(input_path, output_path)
            os.replace(temporary, config_path)
            temporary = None
            report.update(status='applied', configuration_written=True, backup_path=str(backup),
                          calibration_id=next_config['calibration_id'])
            try:
                directory_fd = os.open(config_path.parent, os.O_RDONLY | os.O_DIRECTORY)
                try:
                    os.fsync(directory_fd)
                finally:
                    os.close(directory_fd)
            except OSError as exc:
                # The rename already happened: never incorrectly report that no
                # configuration was written if directory durability sync fails.
                report['durability_warning'] = str(exc)
        finally:
            if temporary is not None:
                temporary.unlink(missing_ok=True)
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('candidate', type=Path)
    parser.add_argument('--config', type=Path, default=DEFAULT_CONFIG)
    parser.add_argument('--params', type=Path, default=DEFAULT_PARAMS)
    parser.add_argument('--max-holdout-error-m', type=float, default=.02)
    parser.add_argument('--apply', action='store_true', help='Explicitly write the reviewed odometry JSON only')
    args = parser.parse_args(argv)
    try:
        result = apply_candidate(args.candidate, args.config, args.params, apply=args.apply,
                                 max_holdout_error_m=args.max_holdout_error_m)
    except (OSError, ValueError, TypeError, KeyError) as exc:
        print(json.dumps(dict(status='rejected', configuration_written=False, error=str(exc)), ensure_ascii=False))
        return 1
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
