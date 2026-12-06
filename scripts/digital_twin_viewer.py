#!/usr/bin/env python3
"""Read-only whole-robot MuJoCo mirror and isolated kinematic previews.

Reads files produced by the telemetry bridge. No ROS, CAN, serial, device,
network, motor-command or model API interface exists in this program. A preview
changes only an in-memory pose; mj_step is deliberately never used.
"""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import time


ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / 'URDF/mobile_robot_original'
DEFAULT_MODEL = PACKAGE / 'mujoco/scene_floating.xml'
DEFAULT_MAPPING = ROOT / 'simulation/config/whole_robot_mapping.json'
PREVIEWS = ('双臂示意并返回', '前移 20 cm 并返回', '左移 20 cm 并返回', '左转 15° 并返回')


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def normalized_base(value):
    """Validate before changing any pose; quaternion order is w,x,y,z."""
    if not isinstance(value, dict) or value.get('valid') is not True:
        return None
    xyz, quat = value.get('xyz'), value.get('quaternion_wxyz')
    if (not isinstance(xyz, (list, tuple)) or len(xyz) != 3
            or not isinstance(quat, (list, tuple)) or len(quat) != 4
            or not all(finite(x) for x in list(xyz) + list(quat))):
        raise ValueError('Invalid base pose')
    norm = math.sqrt(sum(x*x for x in quat))
    if norm < 1e-12:
        raise ValueError('Zero base quaternion')
    return {'xyz': list(xyz), 'quaternion_wxyz': [x/norm for x in quat]}


class PoseBuffer:
    """Hold missing values for display while keeping their unavailable status.

    A new host boot clears the old pose to a visibly unobserved CAD reference.
    Local odometry source changes are counted, never interpreted as motion.
    """
    def __init__(self, known_joints, *, candidates=True):
        self.known_joints = set(known_joints)
        self.candidates = candidates
        self.boot_id = None
        self.mapping_sha256 = None
        self.mapping_changes = 0
        self.positions = {}
        self.base = None
        self.base_identity = None
        self.base_source_changes = 0
        self.snapshot = None
        self.rejected = {}

    def update(self, snapshot):
        if (not isinstance(snapshot, dict) or snapshot.get('schema_version') != 1
                or snapshot.get('kind') != 'digital_twin_snapshot'
                or not isinstance(snapshot.get('boot_id'), str) or not snapshot['boot_id']):
            raise ValueError('Expected a versioned digital_twin_snapshot with boot identity')
        values = snapshot.get('joint_positions_rad_m', {})
        qualities = snapshot.get('joint_quality', {})
        if not isinstance(values, dict) or not isinstance(qualities, dict):
            raise ValueError('Invalid named joint/quality mapping')
        updates, rejected = {}, {}
        for name, value in values.items():
            quality = qualities.get(name, {})
            if name not in self.known_joints:
                rejected[name] = 'unknown_model_joint'
            elif not finite(value):
                rejected[name] = 'invalid_numeric_position'
            elif not isinstance(quality, dict):
                rejected[name] = 'invalid_quality'
            elif not self.candidates and quality.get('calibrated') is not True:
                rejected[name] = 'uncalibrated_candidate_hidden'
            else:
                updates[name] = float(value)
        base = normalized_base(snapshot.get('base_pose'))
        mapping_hash = snapshot.get('mapping_sha256')
        mapping_changed = self.mapping_sha256 is not None and mapping_hash != self.mapping_sha256
        if (self.boot_id is not None and self.boot_id != snapshot['boot_id']) or mapping_changed:
            self.positions.clear()
            self.base = self.base_identity = None
        if mapping_changed:
            self.mapping_changes += 1
        self.mapping_sha256 = mapping_hash
        self.boot_id = snapshot['boot_id']
        self.positions.update(updates)
        if base is not None:
            identity = snapshot['base_pose'].get('identity')
            if self.base_identity is not None and identity != self.base_identity:
                self.base_source_changes += 1
            self.base, self.base_identity = base, copy.deepcopy(identity)
        self.snapshot = copy.deepcopy(snapshot)
        self.rejected = rejected
        return {'updated_joints': sorted(updates),
                'held_joints': sorted(self.known_joints - set(updates)),
                'never_observed_joints': sorted(self.known_joints - set(self.positions)),
                'rejected_joints': rejected, 'base_updated': base is not None,
                'base_display': 'current_local_estimate' if base else
                                'held_previous_local_estimate' if self.base else 'unobserved_CAD_origin',
                'base_source_changes': self.base_source_changes,
                'mapping_sha256': self.mapping_sha256, 'mapping_changes': self.mapping_changes}

    def frame(self):
        return {'joints': dict(self.positions), 'base_pose': copy.deepcopy(self.base)}


def preview_frame(reference, name, elapsed_s, duration_s=6.):
    """Pure reversible, bounded MODEL pose example; never a robot trajectory."""
    if name not in PREVIEWS or not finite(elapsed_s) or not finite(duration_s) or duration_s <= 0:
        raise ValueError('Invalid preview arguments')
    frame = copy.deepcopy(reference)
    phase = min(1., max(0., elapsed_s/duration_s))
    blend = math.sin(math.pi*phase)**2 if 0 < phase < 1 else 0.
    joints = frame.setdefault('joints', {})
    if name == PREVIEWS[0]:
        # The sign is the CAD model convention, not an encoder command mapping.
        for joint, sign in [('openarm_left_joint4', 1), ('openarm_right_joint4', -1)]:
            joints[joint] = joints.get(joint, 0.) + sign*math.radians(15)*blend
    else:
        base = frame.get('base_pose')
        if base is None:
            base = {'xyz': [0., 0., 0.], 'quaternion_wxyz': [1., 0., 0., 0.]}
            frame['base_pose'] = base
        w, x, y, z = base['quaternion_wxyz']
        yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
        if name == PREVIEWS[1]:
            base['xyz'][0] += .2*blend*math.cos(yaw)
            base['xyz'][1] += .2*blend*math.sin(yaw)
        elif name == PREVIEWS[2]:
            base['xyz'][0] -= .2*blend*math.sin(yaw)
            base['xyz'][1] += .2*blend*math.cos(yaw)
        else:
            angle = math.radians(15)*blend/2
            c, s = math.cos(angle), math.sin(angle)
            base['quaternion_wxyz'] = [c*w-s*z, c*x-s*y, c*y+s*x, c*z+s*w]
    return frame


class PlanPlayback:
    """Freeze the local start state and revalidate every file-based preview.

    This reinterprets a plan against the current local snapshot, not a grant to
    execute the original plan or a claim that its original context is current.
    """
    def __init__(self, path, start_snapshot, mapping_path):
        from twin_motion_plan import load_plan, sample_plan
        if not isinstance(start_snapshot, dict) or start_snapshot.get('kind') != 'digital_twin_snapshot':
            raise ValueError('Wait for a telemetry snapshot before loading a plan')
        self.path = Path(path).resolve()
        self.plan = load_plan(self.path)
        self.start_snapshot = copy.deepcopy(start_snapshot)
        self.mapping = json.loads(Path(mapping_path).read_text())
        mapping_hash = hashlib.sha256(json.dumps(self.mapping, sort_keys=True, allow_nan=False).encode()).hexdigest()
        if start_snapshot.get('mapping_sha256') != mapping_hash:
            raise ValueError('Mapping changed after the start snapshot; refresh before previewing')
        self.sample = sample_plan
        self.last_result = None
        self.metadata = {'path': str(self.path), 'sha256': hashlib.sha256(self.path.read_bytes()).hexdigest(),
                         'reinterpreted_against_local_snapshot': True,
                         'hardware_execution_eligible': False,
                         'start_boot_id': start_snapshot.get('boot_id'),
                         'start_snapshot_monotonic_ns': start_snapshot.get('captured_monotonic_ns'),
                         'mapping_sha256': mapping_hash}

    def frame(self, elapsed_s):
        result = self.sample(self.plan, elapsed_s, self.start_snapshot, self.mapping)
        values = result.get('joint_positions_rad_m')
        if not isinstance(values, dict) or not all(finite(v) for v in values.values()):
            raise ValueError('Plan sampler returned invalid model positions')
        base = normalized_base(result.get('base_pose'))
        self.last_result = result
        return {'joints': dict(values), 'base_pose': base}


class MujocoPose:
    def __init__(self, model_path):
        import mujoco
        if mujoco.__version__ != '3.16.0':
            raise ValueError('Use .venv-whole-robot/bin/python (MuJoCo 3.16.0)')
        self.mj = mujoco
        self.model_path = Path(model_path).resolve()
        self.model_sha256 = hashlib.sha256(self.model_path.read_bytes()).hexdigest()
        from viewer_model_cache import load_model
        self.model, self.cache_info = load_model(self.model_path, mujoco)
        if self.model.nu != 0:
            raise ValueError('Only the supplied kinematic model without actuators is accepted')
        from dengo_theme import apply_scene_theme
        apply_scene_theme(self.model, mujoco)
        self.data = mujoco.MjData(self.model)
        self.default_qpos = self.data.qpos.copy()
        self.joints = {self.model.joint(i).name: int(self.model.jnt_qposadr[i])
                       for i in range(self.model.njnt)
                       if int(self.model.jnt_type[i]) != int(mujoco.mjtJoint.mjJNT_FREE)}
        jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, 'floating_base_joint')
        if jid < 0:
            raise ValueError('Use the whole-robot floating-base scene')
        self.base_adr = int(self.model.jnt_qposadr[jid])
        self.mimics = json.loads((PACKAGE/'config/hand_mimic.json').read_text())
        self.slaves = {m['joint'] for m in self.mimics}

    def apply(self, frame):
        qpos = self.default_qpos.copy()
        for name, value in frame['joints'].items():
            if name not in self.joints or name in self.slaves or not finite(value):
                raise ValueError('Invalid active model joint '+str(name))
            qpos[self.joints[name]] = value
        if frame.get('base_pose') is not None:
            base = normalized_base(dict(frame['base_pose'], valid=True))
            qpos[self.base_adr:self.base_adr+7] = base['xyz']+base['quaternion_wxyz']
        for mimic in self.mimics:
            qpos[self.joints[mimic['joint']]] = (mimic['multiplier']*qpos[self.joints[mimic['source']]]
                                                 + mimic['offset'])
        self.data.qpos[:] = qpos
        self.data.qvel[:] = 0
        self.mj.mj_forward(self.model, self.data)
        outside = []
        for i in range(self.model.njnt):
            if self.model.jnt_limited[i]:
                value = float(self.data.qpos[self.model.jnt_qposadr[i]])
                if not self.model.jnt_range[i, 0]-1e-9 <= value <= self.model.jnt_range[i, 1]+1e-9:
                    outside.append(self.model.joint(i).name)
        return outside


def report_state(pose, buffer, status, outside, mode, count):
    snapshot = buffer.snapshot or {}
    return {'schema_version': 1, 'kind': 'digital_twin_viewer_report', 'read_only': True,
            'hardware_control_available': False, 'physical_execution_performed': False,
            'hardware_execution_eligible': False,
            'mode': mode, 'snapshot_count': count, 'model_qpos_count': pose.model.nq,
            'model_path': str(pose.model_path), 'model_sha256': pose.model_sha256,
            'model_cache': getattr(pose, 'cache_info', {}),
            'model_joint_count': pose.model.njnt, 'model_actuator_count': pose.model.nu,
            'mimic_joint_count': len(pose.mimics), 'mujoco_version': pose.mj.__version__,
            'last_snapshot_boot_id': buffer.boot_id,
            'last_snapshot_mapping_sha256': snapshot.get('mapping_sha256'),
            'last_snapshot_captured_monotonic_ns': snapshot.get('captured_monotonic_ns'),
            'pose_status': status,
            'model_positions': {name: float(pose.data.qpos[adr]) for name, adr in pose.joints.items()},
            'outside_model_ranges': outside, 'modalities': snapshot.get('modalities', {}),
            'joint_quality': snapshot.get('joint_quality', {}),
            'withheld_joints': snapshot.get('withheld_joints', {}),
            'base_pose': snapshot.get('base_pose'),
            'limitations': ['Candidate mappings are not physical sign/zero calibration.',
                            'Held or initial CAD values are not fresh measurements.',
                            'Local odometry is not drift-free world localization.',
                            'Kinematic preview only: no dynamics, contact or collision validation.',
                            'Preview examples provide no motor execution path.']}


def save_report(path, report):
    if path is None:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name+'.tmp')
    temporary.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
    temporary.replace(path)


def read_image_bytes(image_info, telemetry_dir):
    """Only load a bounded, hash-matching telemetry JPEG, never arbitrary paths."""
    path = Path(image_info.get('path', ''))
    if path.suffix.lower() != '.jpg' or path.resolve().parent != telemetry_dir.resolve():
        raise ValueError('图像路径不属于遥测目录')
    with path.open('rb') as source:
        raw = source.read(2*1024*1024+1)
    if len(raw) > 2*1024*1024:
        raise ValueError('图像文件超出大小限制')
    digest = image_info.get('sha256')
    if not isinstance(digest, str) or hashlib.sha256(raw).hexdigest() != digest:
        raise ValueError('图像已换帧，等待下一帧')
    return raw


def modality_rows(name, source, captured_ns=None):
    """Display stream reception separately from calibration/channel validity."""
    age = source.get('age_s')
    age_text = f'{age:.3f}' if finite(age) else '未知'
    valid = source.get('valid') is True
    reason = str(source.get('reason', ''))
    data = source.get('data') if isinstance(source.get('data'), dict) else {}
    if name == 'lift':
        turns = source.get('raw_motor_turns', data.get('raw_motor_turns'))
        value = f'{turns:.2f} 圈' if valid and finite(turns) else '当前转数不可用'
        detail = value+'；高度未标定；仅 ROS 接收时刻'
        if not valid:
            detail += '；'+reason
        return [(name, '原始转数' if valid else '不可用', age_text, detail)]
    if name != 'distance':
        return [(name, '新鲜' if valid else '不可用', age_text, reason)]
    channels = source.get('channels') if isinstance(source.get('channels'), dict) else {}
    directions = (('front', '前'), ('right', '右'), ('rear', '后'), ('left', '左'))
    available = sum(valid and isinstance(channels.get(key), dict)
                    and channels[key].get('valid') is True for key, _ in directions)
    verified = (data.get('direction_mapping_verified') is True
                and all(isinstance(channels.get(key), dict)
                        and channels[key].get('direction_verified') is True for key, _ in directions))
    mapping = '方向已确认' if verified else '方向未确认（沿用旧标签）'
    rows = [(name, f'{available}/4 有效', age_text,
             mapping if valid else reason+'；'+mapping)]
    for key, label in directions:
        channel = channels.get(key) if isinstance(channels.get(key), dict) else {}
        ok = valid and channel.get('valid') is True
        address = channel.get('address')
        label += f' 0x{address:02X}' if type(address) is int and 0 <= address <= 255 else ''
        stamp = channel.get('source_stamp_ns')
        channel_age = ((captured_ns-stamp)/1e9 if finite(captured_ns) and finite(stamp)
                       and captured_ns >= stamp else None)
        distance = channel.get('distance_m')
        detail = (f'{distance:.3f} m' if ok and finite(distance)
                  else str(channel.get('reason') or '无有效读数'))
        if not valid:
            detail = reason+'；'+detail
        rows.append(('  测距 '+label, '有效' if ok else '无效',
                     f'{channel_age:.3f}' if channel_age is not None else '未知', detail))
    return rows


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', type=Path, default=DEFAULT_MODEL)
    parser.add_argument('--mapping', type=Path, default=DEFAULT_MAPPING)
    parser.add_argument('--telemetry-dir', type=Path, default=Path('/run/svtrobo-telemetry'))
    parser.add_argument('--headless', action='store_true', help='Forward kinematics only, no GUI/OpenGL context')
    parser.add_argument('--duration-s', type=float, default=0., help='0 = GUI until closed; headless requires 0 < seconds <= 120')
    parser.add_argument('--rate-hz', type=float, default=10.)
    parser.add_argument('--calibrated-only', action='store_true', help='Hide uncalibrated pose candidates')
    parser.add_argument('--plan', type=Path, help='Validate and preview a plan JSON locally; never execute on robot')
    parser.add_argument('--report', type=Path)
    parser.add_argument('--screenshot', type=Path, help='Save the integrated GUI after its first rendered frames')
    parser.add_argument('--legacy-ui', action='store_true', help='Use the previous separate Tk/MuJoCo windows')
    parser.add_argument('--scenario', choices=('studio','lab','monkey','dog'), default='studio',
                        help='Open an animal-room scenario in the existing Facility workspace')
    parser.add_argument('--simulation-only', action='store_true',
                        help='Do not construct the physical execution client; local UI/simulation only')
    parser.add_argument('--welfare', action='store_true',
                        help='Open the animal media controls; never start playback automatically')
    presentation = parser.add_mutually_exclusive_group()
    presentation.add_argument('--display-mode', action='store_true', help='Start in full-screen live robot display')
    presentation.add_argument('--windowed', action='store_true', help='Start in the control workspace instead of the saved display mode')
    args = parser.parse_args(argv)
    if args.scenario!='studio' and (args.headless or args.legacy_ui):
        parser.error('Facility scenarios use the integrated Qt workspace; omit --headless/--legacy-ui')
    if (not finite(args.rate_hz) or not 1 <= args.rate_hz <= 30
            or not finite(args.duration_s) or not 0 <= args.duration_s <= 120
            or args.headless and args.duration_s <= 0):
        parser.error('rate 1..30 Hz; duration 0..120 s; headless duration must be positive')
    # This lazy import consumes only JSON files; it has no hardware writers.
    from digital_twin_state import read_snapshot
    pose = MujocoPose(args.model)
    buffer = PoseBuffer(set(pose.joints)-pose.slaves, candidates=not args.calibrated_only)
    start = time.monotonic()
    count, last_status, outside = 0, {}, []
    outside_seen = set()
    playback = None
    if args.headless:
        while time.monotonic()-start < args.duration_s:
            snapshot = read_snapshot(args.telemetry_dir, args.mapping)
            last_status = buffer.update(snapshot)
            if args.plan and playback is None:
                playback = PlanPlayback(args.plan, snapshot, args.mapping)
            frame = playback.frame(time.monotonic()-start) if playback else buffer.frame()
            outside = pose.apply(frame)
            outside_seen.update(outside)
            count += 1
            time.sleep(1/args.rate_hz)
        report = report_state(pose, buffer, last_status, outside,
                              'local_plan_preview_headless' if playback else 'live_read_only_headless', count)
        if playback:
            report['plan_preview'] = dict(playback.metadata, warnings=playback.last_result.get('preview_warnings', []),
                                          complete=playback.last_result.get('complete'))
        report['outside_model_ranges_seen'] = sorted(outside_seen)
        save_report(args.report, report)
        print(json.dumps({k: report[k] for k in ['kind','snapshot_count','hardware_control_available',
                          'mujoco_version','model_qpos_count','model_joint_count','outside_model_ranges']},
                         ensure_ascii=False))
        return 0
    if args.legacy_ui:
        return gui(args, pose, buffer, read_snapshot, start)
    from twin_dashboard import run_dashboard
    ui_helpers={'PlanPlayback': PlanPlayback,
                                  'read_image_bytes': read_image_bytes,
                                  'report_state': report_state,
                                  'save_report': save_report}
    if args.simulation_only:ui_helpers['motion_client']=None
    return run_dashboard(args, pose, buffer, read_snapshot, start,helpers=ui_helpers)


def gui(args, pose, buffer, read_snapshot, start):
    import tkinter as tk
    from tkinter import ttk, filedialog
    import mujoco.viewer
    from PIL import Image, ImageTk

    ui = tk.Tk()
    ui.title('Dengo Robot Studio · Live mirror / Local preview')
    ui.geometry('760x900+20+30')
    mode = tk.StringVar(value='live')
    message = tk.StringVar(value='等待第一帧；模型初始值是 CAD 姿态，不是真机测量。')
    ttk.Label(ui, text='仅显示与本地预览 · 此窗口没有真机执行接口', font=('', 13, 'bold')).pack(pady=6)
    ttk.Label(ui, text='候选关节映射尚未完成实物标定；底座为局部里程计坐标。').pack()
    bar = ttk.Frame(ui); bar.pack(fill='x', padx=8, pady=8)
    ttk.Radiobutton(bar, text='实时镜像', variable=mode, value='live').pack(side='left')
    ttk.Radiobutton(bar, text='本地规划预览', variable=mode, value='preview').pack(side='left')
    preset = tk.StringVar(value=PREVIEWS[0])
    ttk.Combobox(bar, textvariable=preset, values=PREVIEWS, state='readonly', width=23).pack(side='left', padx=8)
    preview = {'reference': None, 'start': None, 'name': None, 'plan': None, 'error': None}
    def begin_preview():
        mode.set('preview')
        preview.update(reference=buffer.frame(), start=time.monotonic(), name=preset.get(), plan=None, error=None)
    ttk.Button(bar, text='预览一次', command=begin_preview).pack(side='left')
    def load_preview(path=None):
        if path is None:
            path=filedialog.askopenfilename(parent=ui,title='加载本地规划 JSON',filetypes=[('JSON','*.json')])
        if not path:return
        try:
            playback=PlanPlayback(path,buffer.snapshot,args.mapping)
            playback.frame(0.)  # Validate sampling before replacing a previous preview.
        except (OSError,ValueError,TypeError,KeyError,ImportError) as exc:
            preview['error']='规划未加载：'+str(exc);message.set(preview['error']);return
        preview.update(reference=buffer.frame(), start=time.monotonic(), name=None, plan=playback, error=None)
        mode.set('preview')
    ttk.Button(ui,text='加载规划 JSON · 仅本地预览',command=load_preview).pack(pady=2)
    ttk.Label(ui, textvariable=message, wraplength=730, foreground='#7b4b00').pack(fill='x', padx=10)
    notebook = ttk.Notebook(ui); notebook.pack(fill='both', expand=True, padx=8, pady=6)
    status_page, camera_page, details_page = (ttk.Frame(notebook) for _ in range(3))
    notebook.add(status_page, text='数据质量'); notebook.add(camera_page, text='真机双目 RGB'); notebook.add(details_page, text='原始模态 / 关节')
    columns = ('source','valid','age','reason')
    tree = ttk.Treeview(status_page, columns=columns, show='headings', height=12)
    for name,label,width in [('source','来源',170),('valid','数据流',90),('age','数据年龄(s)',100),('reason','说明',340)]:
        tree.heading(name,text=label);tree.column(name,width=width)
    tree.pack(fill='x',expand=False)
    detail = tk.Text(details_page, wrap='none', font=('DejaVu Sans Mono',9));detail.pack(fill='both',expand=True)
    ttk.Label(camera_page,text='真实相机原始图像；不是 MuJoCo 渲染图。未校正，暂无深度。').pack(pady=5)
    camera_widgets={};camera_refs={};image_versions={}
    for eye in ('left','right'):
        ttk.Label(camera_page,text='左眼' if eye=='left' else '右眼').pack()
        widget=ttk.Label(camera_page,text='等待有效图像');widget.pack(pady=5);camera_widgets[eye]=widget
    opened=True
    def close():
        nonlocal opened
        opened=False
    ui.protocol('WM_DELETE_WINDOW',close)
    last_status={};outside=[];outside_seen=set();count=0;last_read=-1.;last_detail=-1.;last_report=None;previous_mode='live';read_error=None;pending_plan=args.plan
    with mujoco.viewer.launch_passive(pose.model,pose.data) as viewer:
        viewer.cam.lookat[:]=[0,0,.9];viewer.cam.distance=2.8;viewer.cam.azimuth=135;viewer.cam.elevation=-12
        viewer.opt.geomgroup[3]=0
        while opened and viewer.is_running() and (not args.duration_s or time.monotonic()-start<args.duration_s):
            now=time.monotonic()
            if now-last_read>=1/args.rate_hz:
                try:
                    snapshot=read_snapshot(args.telemetry_dir,args.mapping)
                    last_status=buffer.update(snapshot);count+=1;read_error=None
                except (OSError,ValueError,TypeError,KeyError) as exc:
                    # Preserve last display, but show the current error plainly.
                    read_error=str(exc);snapshot=None
                    last_status=dict(last_status,updated_joints=[],held_joints=sorted(buffer.known_joints),read_error=read_error)
                    for item in tree.get_children():tree.delete(item)
                    tree.insert('', 'end', values=('snapshot','不可用','未知',read_error))
                    for widget in camera_widgets.values():widget.configure(image='',text='遥测读取失败，图像已隐藏')
                    camera_refs.clear()
                last_read=now
                if snapshot:
                    if pending_plan is not None:
                        load_preview(pending_plan);pending_plan=None
                    for item in tree.get_children():tree.delete(item)
                    for name,source in snapshot.get('modalities',{}).items():
                        for row in modality_rows(name, source, snapshot.get('captured_monotonic_ns')):
                            tree.insert('', 'end', values=row)
                    zed=snapshot.get('modalities',{}).get('zed',{})
                    zdata=zed.get('data') or {}
                    for eye,widget in camera_widgets.items():
                        image_info=zdata.get('images',{}).get(eye,{})
                        if not zed.get('valid'):
                            widget.configure(image='',text='相机数据无效/过期；未显示旧图');camera_refs.pop(eye,None);continue
                        digest=image_info.get('sha256')
                        if digest==image_versions.get(eye) and eye in camera_refs:continue
                        try:
                            raw=read_image_bytes(image_info,args.telemetry_dir)
                            import io
                            with Image.open(io.BytesIO(raw)) as source_image:
                                image=source_image.convert('RGB');image.thumbnail((650,285))
                            camera_refs[eye]=ImageTk.PhotoImage(image)
                            widget.configure(image=camera_refs[eye],text='');image_versions[eye]=digest
                        except (OSError,ValueError) as exc:
                            widget.configure(image='',text=str(exc));camera_refs.pop(eye,None)
                    if now-last_detail>=.5:
                        shown={'joint_quality':snapshot.get('joint_quality'), 'withheld_joints':snapshot.get('withheld_joints'),
                               'base_pose':snapshot.get('base_pose'), 'modalities':snapshot.get('modalities')}
                        detail.configure(state='normal');detail.delete('1.0','end');detail.insert('1.0',json.dumps(shown,ensure_ascii=False,indent=2));detail.configure(state='disabled');last_detail=now
            selected=mode.get()
            if selected=='live':
                frame=buffer.frame();preview['reference']=None;preview['plan']=None
            else:
                if preview['reference'] is None or previous_mode=='live' and preview['start'] is None:
                    preview.update(reference=buffer.frame(),start=None,name=preset.get())
                elapsed=0. if preview['start'] is None else now-preview['start']
                frame=(preview['plan'].frame(elapsed) if preview['plan'] is not None
                       else preview_frame(preview['reference'],preview['name'],elapsed))
            previous_mode=selected
            outside=pose.apply(frame)
            outside_seen.update(outside)
            if buffer.snapshot:
                observed=len(last_status.get('updated_joints',[]));held=len(last_status.get('held_joints',[]))
                label='实时候选姿态' if selected=='live' else '仅本地运动学预览，真机没有执行'
                version=str(buffer.mapping_sha256 or 'unknown')[:12]
                message.set(f'{label}；映射版本 {version}；本帧映射 {observed} 关节，保留/未知 {held}。底座：{last_status.get("base_display","unknown")}。'
                            + (f' 超出模型占位范围：{", ".join(outside)}' if outside else '')
                            + (' 当前读取失败，显示冻结：'+read_error if read_error else '')
                            + (' '+preview['error'] if preview['error'] else ''))
            last_report=report_state(pose,buffer,last_status,outside,selected,count)
            last_report['outside_model_ranges_seen']=sorted(outside_seen)
            if preview['plan'] is not None:
                playback=preview['plan']
                last_report['plan_preview']=dict(playback.metadata,warnings=playback.last_result.get('preview_warnings',[]),
                                                 complete=playback.last_result.get('complete'))
                message.set(message.get()+' 规划冻结版本 '+playback.metadata['mapping_sha256'][:12]
                            +'；按本地起点重新预览，不是获准执行的轨迹。')
            ui.update();viewer.sync();time.sleep(.02)
    if last_report is not None:save_report(args.report,last_report)
    ui.destroy()
    return 0


if __name__=='__main__':
    raise SystemExit(main())
