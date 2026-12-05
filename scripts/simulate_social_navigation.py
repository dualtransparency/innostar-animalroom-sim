#!/usr/bin/env python3
"""离线整机动作预览及有限几何筛查；无 ROS/CAN、无真机执行入口。

用法：.venv-whole-robot/bin/python scripts/simulate_social_navigation.py
      --output log/social_navigation_20261019
生成报告、采样 CSV、四组 GIF 和总览图。CAD 零位为假设起点；禁止将
预览成功解读为通过动力学、实物碰撞、真实底盘距离或执行安全验收。
"""
import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import resource
import sys

from social_navigation_actions import ACTIONS, plan_summary, sample_action

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / 'URDF/mobile_robot_original'
SCENE = PACKAGE / 'mujoco/scene_floating.xml'
ELBOWS = {'can0:4': ('openarm_left_joint4', 1.),
          'can1:4': ('openarm_right_joint4', -1.)}


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def collision_pairs(model):
    """Visual mesh convex hull pairs, omitting rigid/same/adjacent weld groups.

    Only pairs involving an elbow-descendant body need rechecking for these
    trajectories. Adjacent joints contain intended mesh overlaps at bearings.
    This is explicitly a limited CAD check, not an environment collision scene.
    """
    roots = {model.body('openarm_left_link4').id, model.body('openarm_right_link4').id}
    moving = set()
    for body in range(1, model.nbody):
        ancestor = body
        while ancestor:
            if ancestor in roots:
                moving.add(body)
                break
            ancestor = int(model.body_parentid[ancestor])
    weld_parents = {}
    for body in range(1, model.nbody):
        weld = int(model.body_weldid[body])
        parent = int(model.body_parentid[body])
        if weld and int(model.body_weldid[parent]) != weld:
            weld_parents[weld] = int(model.body_weldid[parent])
    selected = [i for i in range(model.ngeom) if model.geom_group[i] == 1]
    pairs = []
    for ix, first in enumerate(selected):
        first_body = int(model.geom_bodyid[first])
        first_weld = int(model.body_weldid[first_body])
        for second in selected[ix+1:]:
            second_body = int(model.geom_bodyid[second])
            second_weld = int(model.body_weldid[second_body])
            if first_body not in moving and second_body not in moving:
                continue
            if first_weld == second_weld or weld_parents.get(first_weld) == second_weld or weld_parents.get(second_weld) == first_weld:
                continue
            pairs.append((first, second))
    return pairs


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--sample-period', type=float, default=.05)
    parser.add_argument('--no-render', action='store_true')
    parser.add_argument('--render-only', action='store_true',
                        help='仅重画已有报告；核对模型/动作摘要，不重跑几何筛查')
    args = parser.parse_args()
    if args.no_render and args.render_only:
        parser.error('--no-render and --render-only are mutually exclusive')
    if not math.isfinite(args.sample_period) or not .01 <= args.sample_period <= .1:
        parser.error('--sample-period must be 0.01..0.1 seconds')
    source_hashes = {'scene_sha256': sha(SCENE),
                     'model_urdf_sha256': sha(PACKAGE / 'urdf/mobile_robot_original.urdf'),
                     'trajectory_source_sha256': sha(ROOT / 'scripts/social_navigation_actions.py'),
                     'simulation_source_sha256': sha(Path(__file__))}
    original_address_limit = resource.getrlimit(resource.RLIMIT_AS)
    compile_limit = 4 * 1024**3
    if original_address_limit[0] != resource.RLIM_INFINITY:
        compile_limit = min(compile_limit, original_address_limit[0])
    resource.setrlimit(resource.RLIMIT_AS, (compile_limit, original_address_limit[1]))
    os.environ.setdefault('MUJOCO_GL', 'egl')
    os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
    os.environ.setdefault('OMP_NUM_THREADS', '1')
    import mujoco
    import numpy as np
    if mujoco.__version__ != '3.16.0':
        raise SystemExit('Use .venv-whole-robot/bin/python with MuJoCo 3.16.0')
    sys.path.insert(0, str(PACKAGE / 'scripts'))
    from pose_mapping import PoseMapper
    model = mujoco.MjModel.from_xml_path(str(SCENE))
    # The board's headless EGL framebuffer does not reliably support MSAA.
    # These rendering-only settings leave geometry and motion unchanged.
    model.vis.quality.offsamples = 0
    model.vis.quality.shadowsize = 512
    if model.nu != 0:
        raise SystemExit('Unexpected actuator-enabled model; review the offline preview')
    data = mujoco.MjData(model)
    mapper = PoseMapper(model, ROOT / 'simulation/config/whole_robot_mapping.json', allow_uncalibrated=True)
    index = mapper.index
    base_index = index['floating_base_joint']
    pairs = collision_pairs(model)
    pair_array = np.array(pairs, dtype=int)
    pair_bounds = model.geom_rbound[pair_array[:, 0]] + model.geom_rbound[pair_array[:, 1]]
    fromto = np.zeros(6)
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    cached_report = None
    if args.render_only:
        cached_report = json.loads((output / 'simulation_report.json').read_text())
        for key in ('scene_sha256', 'model_urdf_sha256', 'trajectory_source_sha256'):
            if cached_report.get(key) != source_hashes[key]:
                raise SystemExit(f'Cached report {key} mismatch; run full simulation again')
        if set(cached_report.get('actions', {})) != set(ACTIONS):
            raise SystemExit('Cached report does not contain all four actions')
        args.sample_period = cached_report['geometry_screen']['period_s_at_most']

    def apply(direction, t):
        sample = sample_action(direction, t)
        data.qpos[:] = model.qpos0
        data.qpos[base_index:base_index+3] = sample['base_xyz_m']
        data.qpos[base_index+3:base_index+7] = [1., 0., 0., 0.]
        for key, (name, sign) in ELBOWS.items():
            data.qpos[index[name]] = sign * sample['arm_delta_rad'][key]
        for bus, prefix in [('can0', 'lh'), ('can1', 'rh')]:
            for channel, finger in enumerate(('index', 'middle', 'ring', 'pinky'), 2):
                data.qpos[index[f'{prefix}_{finger}_mcp_pitch']] = -sample['hand_delta_raw'][bus][channel] / 255. * 1.6
        # Steering follows the planned direction. Wheel phase is ideal rolling
        # with the imported proxy radius, not a calibrated hardware conversion.
        target = ACTIONS[direction]['base_target_m']
        lateral = bool(target[1])
        steer = (math.copysign(math.pi/2, target[1]) if lateral else 0.)
        steer *= min(1., max(0., t / 2.))
        travel = math.dist(sample['base_xyz_m'], [0., 0., 0.])
        for wheel in ('front_left', 'front_right', 'rear_left', 'rear_right'):
            radius = model.geom(wheel+'_wheel_link_proxy').size[0]
            data.qpos[index[wheel+'_steer_joint']] = steer
            data.qpos[index[wheel+'_wheel_joint']] = travel / radius * (-1. if target[0] < 0. else 1.)
        mapper.apply_mimic(data)
        data.qvel[:] = 0.
        mujoco.mj_forward(model, data)
        return sample

    def distances():
        bounds = np.linalg.norm(data.geom_xpos[pair_array[:, 0]] - data.geom_xpos[pair_array[:, 1]], axis=1) - pair_bounds
        found = {}
        for at in np.flatnonzero(bounds < .05):
            first, second = pairs[int(at)]
            distance = float(mujoco.mj_geomDistance(model, data, first, second, .05, fromto))
            if distance < .05:
                found[(first, second)] = distance
        return found

    apply('up', 0.)
    baseline_distances = distances()
    reports = cached_report['actions'] if cached_report else {}
    for direction, action in (() if args.render_only else ACTIONS.items()):
        times = np.linspace(0., action['duration_s'], math.ceil(action['duration_s']/args.sample_period)+1)
        min_pairs = {}
        outside = set()
        max_position, max_speed = 0., 0.
        with (output / f'{direction}_samples.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['time_s', 'phase', 'x_m', 'y_m', 'vx_m_s', 'vy_m_s',
                             'left_J4_delta_deg', 'right_J4_delta_deg', 'left_four_finger_delta_raw', 'right_four_finger_delta_raw'])
            for t in times:
                sample = apply(direction, float(t))
                if not np.isfinite(data.qpos).all():
                    raise RuntimeError('Nonfinite model state')
                for j in range(model.njnt):
                    if model.jnt_limited[j]:
                        q = data.qpos[model.jnt_qposadr[j]]
                        if not model.jnt_range[j, 0]-1e-9 <= q <= model.jnt_range[j, 1]+1e-9:
                            outside.add(model.joint(j).name)
                for pair, distance in distances().items():
                    if distance < min_pairs.get(pair, {}).get('distance_m', .05):
                        min_pairs[pair] = {'distance_m': distance, 'time_s': float(t)}
                max_position = max(max_position, math.dist(sample['base_xyz_m'], [0., 0., 0.]))
                max_speed = max(max_speed, math.dist(sample['base_velocity_m_s'], [0., 0., 0.]))
                writer.writerow([round(float(t), 6), sample['phase'], *sample['base_xyz_m'][:2],
                                 *sample['base_velocity_m_s'][:2],
                                 *(math.degrees(sample['arm_delta_rad'][key]) for key in ELBOWS),
                                 sample['hand_delta_raw']['can0'][2], sample['hand_delta_raw']['can1'][2]])
        intersections = []
        for (first, second), item in min_pairs.items():
            if item['distance_m'] < -.001:
                baseline = baseline_distances.get((first, second), .05)
                intersections.append({**item, 'geoms': [model.geom(first).name or f'geom_{first}', model.geom(second).name or f'geom_{second}'],
                                      'bodies': [model.body(int(model.geom_bodyid[i])).name for i in (first, second)],
                                      'reference_distance_m': baseline,
                                      'new_or_deepened_over_2mm': item['distance_m'] < min(-.001, baseline-.002)})
        intersections.sort(key=lambda item: item['distance_m'])
        reports[direction] = {'plan': plan_summary(direction), 'samples_checked': len(times),
                              'planned_max_distance_m': max_position, 'planned_peak_base_speed_m_s': max_speed,
                              'outside_model_ranges': sorted(outside),
                              'kinematic_trajectory_passed': not outside and max_position < 1.,
                              'geometry_screen_passed': not intersections,
                              'closest_screened_distance_m': min((v['distance_m'] for v in min_pairs.values()), default=.05),
                              'mesh_convex_hull_intersections_over_1mm': intersections,
                              'hardware_execution_eligible': False}
        (output / f'{direction}_geometry.json').write_text(
            json.dumps(reports[direction], ensure_ascii=False, indent=2, allow_nan=False)+'\n')
        print(json.dumps({'direction': direction, 'samples': len(times), 'distance_m': max_position,
                          'model_range_errors': sorted(outside), 'hull_intersections': len(intersections)}, ensure_ascii=False), flush=True)

    artifacts, render_error = [], None
    if not args.no_render:
        try:
            # EGL maps a large virtual GPU address region. Keeping the model
            # compiler's 4 GiB virtual-address cap causes FBO failure/segfault;
            # restore the inherited limit before creating the GL context.
            resource.setrlimit(resource.RLIMIT_AS, original_address_limit)
            from PIL import Image, ImageDraw, ImageFont
            font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 14)
            small = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 12)
            rows = []
            with mujoco.Renderer(model, height=360, width=400) as renderer:
                camera = mujoco.MjvCamera()
                camera.lookat[:] = [.1, 0., .8]
                camera.distance, camera.azimuth, camera.elevation = 2.8, 135, -12
                option = mujoco.MjvOption()
                option.geomgroup[3] = 0

                def frame(direction, t):
                    sample = apply(direction, t)
                    renderer.update_scene(data, camera=camera, scene_option=option)
                    picture = Image.new('RGB', (400, 438), (25, 29, 35))
                    picture.paste(Image.fromarray(renderer.render()), (0, 78))
                    draw = ImageDraw.Draw(picture)
                    draw.text((9, 5), f"{direction.upper()}  {ACTIONS[direction]['name_en']}  {t:.1f}s", font=font, fill='white')
                    draw.text((9, 27), f"x={sample['base_xyz_m'][0]:+.2f}m y={sample['base_xyz_m'][1]:+.2f}m | {sample['phase']}", font=small, fill=(180, 210, 240))
                    draw.text((9, 49), 'CAD PREVIEW / UNCALIBRATED / NO HARDWARE APPROVAL', font=small, fill=(255, 195, 110))
                    # Stable plan-view marker makes lateral/forward travel visible.
                    origin = (352, 385)
                    draw.line([(origin[0]-35, origin[1]), (origin[0]+35, origin[1])], fill=(80, 90, 100))
                    draw.line([(origin[0], origin[1]-35), (origin[0], origin[1]+35)], fill=(80, 90, 100))
                    x, y = sample['base_xyz_m'][:2]
                    point = (origin[0]-y*50., origin[1]-x*50.)
                    draw.line([origin, point], fill=(30, 220, 160), width=3)
                    draw.ellipse([point[0]-4, point[1]-4, point[0]+4, point[1]+4], fill=(30, 220, 160))
                    return picture

                for direction, action in ACTIONS.items():
                    key_times = [0., action['base_interval_s'][0], sum(action['base_interval_s'])/2,
                                 action['base_interval_s'][1], action['duration_s']]
                    row = Image.new('RGB', (400*5, 438))
                    for i, t in enumerate(key_times):
                        row.paste(frame(direction, t), (i*400, 0))
                    rows.append(row)
                    gif_times = np.linspace(0., action['duration_s'], math.ceil(action['duration_s']*8)+1)
                    frames = [frame(direction, float(t)) for t in gif_times]
                    gif_path = output / f'{direction}_preview.gif'
                    frames[0].save(gif_path, save_all=True, append_images=frames[1:], duration=125,
                                   loop=0, disposal=2, optimize=False)
                    artifacts.append(str(gif_path))
                sheet = Image.new('RGB', (400*5, 438*4))
                for i, row in enumerate(rows):
                    sheet.paste(row, (0, i*438))
                sheet.save(output / 'four_actions_contact_sheet.png')
                artifacts.append(str(output / 'four_actions_contact_sheet.png'))
        except Exception as exc:
            render_error = f'{type(exc).__name__}: {exc}'
            print('Rendering unavailable: ' + render_error, flush=True)

    blockers = [
        'All imported collision masks are disabled; explicit convex-hull distance screening is limited and excludes adjacent/rigid groups.',
        'No actuators or validated dynamics, inertia, controller tracking, wheel slip or stopping distance model.',
        'Native elbow +delta maps to CAD left + / right - by prior direction evidence; exact zero offsets and other joints remain uncalibrated.',
        'CAD zero arms/lift and open fingers are hypothetical reference poses; no current hardware pose was read.',
        'Real base odometry, wheel encoder distance scale and measured displacement termination are unavailable; planned <1m is not a physical guarantee.',
        '40-50 degree / 2-2.5 second elbows exceed the previously attended 20 degree / 4 second envelope; prior outward tracking still missed 2 degree acceptance.',
        'Thumbs remain fixed; O6 physical mounting and raw-angle calibration remain incomplete; hardware raw origins require fresh validation.',
    ]
    if any(not item['geometry_screen_passed'] for item in reports.values()):
        blockers.append('Convex-hull intersections were detected; inspect reported bodies and imported geometry before claiming collision-free motion.')
    report = {'schema_version': 1, 'kind': 'offline_social_navigation_candidate_simulation',
              'hardware_commands_sent': False, 'hardware_execution_eligible': False,
              'mujoco_version': mujoco.__version__, 'model_scene': str(SCENE.relative_to(ROOT)),
              **source_hashes,
              'reference_pose': 'CAD qpos0, lift 0m CAD reference, fingers raw255; not live robot state',
              'geometry_screen': {'pair_count': len(pairs), 'period_s_at_most': args.sample_period,
                                  'method': 'explicit mj_geomDistance on imported visual mesh convex hulls; 50mm broadphase band',
                                  'all_model_collision_masks_disabled': bool(np.all(model.geom_contype == 0) and np.all(model.geom_conaffinity == 0)),
                                  'actuator_count': int(model.nu),
                                  'coverage': 'nonadjacent nonrigid pairs involving descendants of either elbow; no environment obstacles'},
              'wheel_animation': 'ideal rolling using imported 0.103m proxy radius; not calibrated hardware encoder mapping',
              'blockers': blockers, 'actions': reports, 'artifacts': artifacts, 'render_error': render_error,
              'kinematic_trajectory_passed': all(item['kinematic_trajectory_passed'] for item in reports.values())}
    if cached_report:
        report['geometry_simulation_source_sha256'] = cached_report.get(
            'geometry_simulation_source_sha256', cached_report['simulation_source_sha256'])
        report['geometry_reused_from_verified_report'] = True
        if 'geometry_recovery_note' in cached_report:
            report['geometry_recovery_note'] = cached_report['geometry_recovery_note']
    (output / 'simulation_report.json').write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
    print(json.dumps({'report': str(output / 'simulation_report.json'), 'kinematic_trajectory_passed': report['kinematic_trajectory_passed'],
                      'hardware_execution_eligible': False, 'artifacts': artifacts, 'render_error': render_error}, ensure_ascii=False))
    if not report['kinematic_trajectory_passed'] or render_error:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
