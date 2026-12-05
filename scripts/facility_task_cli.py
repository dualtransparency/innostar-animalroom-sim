#!/usr/bin/env python3
"""Agent-friendly offline facility workflow. Never dispatches robot commands.

All operations produce local simulation/review artifacts. No UI, device, ROS,
service or physical execution client is imported. Use the existing robot venv.
"""
import argparse
import json
from pathlib import Path


def read_json(path):
    from animalroom_mission import _storage_path
    path = _storage_path(path)
    if path.stat().st_size > 16*1024*1024:
        raise ValueError('Input exceeds 16 MiB')
    value = json.loads(path.read_text())
    if not isinstance(value, dict):
        raise ValueError('Expected a JSON object')
    return value


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    plan = commands.add_parser('plan', help='Compile a semantic request into a simulation patrol')
    plan.add_argument('--scenario', choices=('dog','monkey'))
    plan.add_argument('--room')
    plan.add_argument('--targets', nargs='+')
    plan.add_argument('--limit', type=int, default=3)
    plan.add_argument('--request', type=Path, help='JSON: scenario, target_ids or room_id, limit, speed_m_s, dwell_s')
    plan.add_argument('--output', type=Path, required=True)
    run = commands.add_parser('run', help='Replay locally without graphics; no sensor/image claims')
    run.add_argument('--mission', type=Path, required=True)
    run.add_argument('--output', type=Path, required=True)
    run.add_argument('--max-sim-seconds', type=float, default=3600.)
    resume = commands.add_parser('resume', help='Resume a saved simulation checkpoint only')
    resume.add_argument('--checkpoint', type=Path, required=True)
    resume.add_argument('--max-sim-seconds', type=float, default=3600.)
    register = commands.add_parser('register', help='Fit a rigid planar map-to-odometry transform')
    register.add_argument('--input', type=Path, required=True)
    register.add_argument('--output', type=Path, required=True)
    export = commands.add_parser('export', help='Write a real-room transfer review, never submit it')
    export.add_argument('--mission', type=Path, required=True)
    export.add_argument('--registration', type=Path)
    export.add_argument('--localization', type=Path)
    export.add_argument('--validation', type=Path)
    export.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    try:
        if args.command == 'plan':
            from animalroom_mission import list_targets
            from animalroom_patrol import plan_patrol, save_plan, summary
            request = read_json(args.request) if args.request else {}
            scenario = request.get('scenario', args.scenario)
            if scenario not in ('dog','monkey'):
                raise ValueError('Specify dog or monkey')
            ids = request.get('target_ids', args.targets)
            if ids is None:
                limit = request.get('limit', args.limit)
                if type(limit) is not int or not 1 <= limit <= 64:
                    raise ValueError('limit must be 1..64')
                room = request.get('room_id', args.room)
                targets = [t for t in list_targets(scenario) if t['candidate_visible'] and
                           (room is None or t['room_id'] == room)]
                ids = [t['id'] for t in targets[:limit]]
            mission = plan_patrol(scenario, ids, speed=request.get('speed_m_s', .2),
                                  dwell_s=request.get('dwell_s', 10.),
                                  optimize_order=request.get('optimize_order', True))
            save_plan(args.output, mission)
            result = {'artifact':str(args.output),'summary':summary(mission)}
        elif args.command in ('run','resume'):
            from animalroom_mission import _finite
            from animalroom_patrol import PatrolRun, load_plan
            if not _finite(args.max_sim_seconds) or not 0 < args.max_sim_seconds <= 86400:
                raise ValueError('Simulation budget must be 0..86400 seconds')
            run = PatrolRun(load_plan(args.mission), result_dir=args.output) if args.command == 'run' else PatrolRun.restore(args.checkpoint)
            if args.command == 'resume':
                run.resume()
            # Headless replay cannot create rendered camera observations.
            for _ in range(int(args.max_sim_seconds/.1)+1):
                if run.status()['state'] != 'running':
                    break
                run.advance(.1)
                for entry in list(run.capture_pending):
                    run.acknowledge_capture(entry['id'])
            if run.status()['state'] == 'running':
                run.pause()
            result = {'status':run.status(), 'rendered_images_available':False,
                      'checkpoint':str(run.run_dir/'checkpoint.json') if run.run_dir else None}
        elif args.command == 'register':
            from animalroom_registration import fit_registration, save_registration
            inputs = read_json(args.input)
            registration = fit_registration(inputs['map_points_xy_m'], inputs['odom_points_xy_m'],
                                              metadata=inputs.get('metadata'))
            save_registration(args.output, registration)
            result = {'artifact':str(args.output),'registration':registration}
        else:
            from animalroom_registration import load_registration, load_localization, export_mission_proposals
            from animalroom_patrol import load_plan
            result = export_mission_proposals(load_plan(args.mission),
                load_registration(args.registration) if args.registration else None,
                load_localization(args.localization) if args.localization else None, args.output,
                validation_report=read_json(args.validation) if args.validation else None)
        print(json.dumps({'source':'offline_facility_workflow','hardware_commands_sent':False,
                          'result':result}, ensure_ascii=False, allow_nan=False))
        return 0
    except (OSError, ValueError, TypeError, KeyError) as exc:
        parser.exit(2, 'Offline workflow: '+str(exc)+'\n')


if __name__ == '__main__':
    raise SystemExit(main())
