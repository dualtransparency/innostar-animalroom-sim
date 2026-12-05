#!/usr/bin/env python3
"""Reusable local route shapes, without execution tickets or device interfaces.

Templates contain metres in the robot's starting body frame. Loading one at a
new observation relocates the shape; it is not global/map localization.
"""
import hashlib
import json
import math
import os
from pathlib import Path
import tempfile


MAX_POINTS = 256
MAX_BYTES = 128 * 1024
CUES = ('none', 'gentle_wave')


def _finite(value):
    try:
        return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)
    except OverflowError:
        return False


def reference_pose(snapshot):
    base = snapshot.get('base_pose') if isinstance(snapshot, dict) else None
    if not isinstance(base, dict) or base.get('valid') is not True:
        raise ValueError('当前局部里程不可用，不能记录路线起点')
    xyz, quat = base.get('xyz'), base.get('quaternion_wxyz')
    if (not isinstance(xyz, (list, tuple)) or len(xyz) != 3
            or not isinstance(quat, (list, tuple)) or len(quat) != 4
            or not all(_finite(v) for v in list(xyz)+list(quat))):
        raise ValueError('路线起点姿态无效')
    norm = math.hypot(*quat)
    if abs(norm-1.) > 1e-4 or max(abs(xyz[0]), abs(xyz[1])) > 1e6:
        raise ValueError('路线起点姿态超出数值范围')
    w, x, y, z = quat
    return float(xyz[0]), float(xyz[1]), math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))


def _points(values):
    if not isinstance(values, (list, tuple)) or not 1 <= len(values) <= MAX_POINTS:
        raise ValueError('路线需要 1–256 个途经点')
    result = []
    for point in values:
        if (not isinstance(point, (list, tuple)) or len(point) != 2
                or not all(_finite(v) and abs(v) <= 1e6 for v in point)):
            raise ValueError('路点必须是有效的有限米制坐标')
        result.append([float(v) for v in point])
    return result


def validate_route_record(record):
    fields = {'schema_version', 'kind', 'name', 'coordinate_frame',
              'points_body_xy_m', 'speed_m_s', 'upper_body_cue'}
    if (not isinstance(record, dict) or set(record) != fields
            or type(record.get('schema_version')) is not int or record['schema_version'] != 1
            or record.get('kind') != 'local_route_template'
            or record.get('coordinate_frame') != 'robot_start'):
        raise ValueError('路线模板格式不正确；不能导入执行票据或控制请求')
    name = record.get('name')
    if not isinstance(name, str) or not name.strip() or len(name.strip()) > 80 or any(ord(c) < 32 for c in name):
        raise ValueError('路线名称需要 1–80 个普通字符')
    speed = record.get('speed_m_s')
    if not _finite(speed) or not .02 <= speed <= .5 or record.get('upper_body_cue') not in CUES:
        raise ValueError('路线速度或臂手动作设置不正确')
    return dict(schema_version=1, kind='local_route_template', name=name.strip(),
                coordinate_frame='robot_start', points_body_xy_m=_points(record['points_body_xy_m']),
                speed_m_s=float(speed), upper_body_cue=record['upper_body_cue'])


def make_route_record(name, points, snapshot, *, speed=.12, upper_body_cue='gentle_wave'):
    x0, y0, yaw = reference_pose(snapshot)
    c, s = math.cos(yaw), math.sin(yaw)
    relative = []
    for x, y in _points(points):
        dx, dy = x-x0, y-y0
        relative.append([c*dx+s*dy, -s*dx+c*dy])
    return validate_route_record(dict(schema_version=1, kind='local_route_template',
        name=name, coordinate_frame='robot_start', points_body_xy_m=relative,
        speed_m_s=speed, upper_body_cue=upper_body_cue))


def place_route_record(record, snapshot):
    record = validate_route_record(record)
    x0, y0, yaw = reference_pose(snapshot)
    c, s = math.cos(yaw), math.sin(yaw)
    return _points([[x0+c*x-s*y, y0+s*x+c*y] for x, y in record['points_body_xy_m']])


def save_route(directory, record):
    record = validate_route_record(record)
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    # The display name is never interpreted as a filesystem path.
    filename = hashlib.sha256(record['name'].encode('utf-8')).hexdigest()[:24]+'.json'
    path = directory/filename
    raw = json.dumps(record, ensure_ascii=False, indent=2, allow_nan=False)+'\n'
    if len(raw.encode('utf-8')) > MAX_BYTES:
        raise ValueError('路线模板过大')
    fd, temporary = tempfile.mkstemp(prefix='.route-', suffix='.tmp', dir=directory)
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as stream:
            stream.write(raw)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)
    return path


def load_route(path):
    with Path(path).open('rb') as stream:
        raw = stream.read(MAX_BYTES+1)
    if len(raw) > MAX_BYTES:
        raise ValueError('路线模板超过文件大小限制')
    return validate_route_record(json.loads(raw))


def interrupted_route_record(document, snapshot, *, speed=.05):
    """Keep remaining odom targets fixed; never replay a saved command/program."""
    start=reference_pose(snapshot)
    base=snapshot['base_pose'];identity=base.get('identity')
    if (not isinstance(document,dict) or type(document.get('schema_version')) is not int
            or document.get('schema_version')!=1 or document.get('kind')!='interrupted_route'):
        raise ValueError('不是可恢复的路线检查点')
    if (document.get('stop_confirmed') is not True or document.get('automatic_resume_allowed') is not False
            or document.get('requires_new_preview') is not True):
        raise ValueError('中断任务尚未确认停稳，不能载入恢复路线')
    keys=('boot_id','session_id','calibration_id')
    if (not isinstance(identity,dict) or not all(isinstance(identity.get(k),str) and identity[k] for k in keys)
            or document.get('boot_id')!=snapshot.get('boot_id')
            or document.get('odometry_identity')!={k:identity[k] for k in keys}):
        raise ValueError('开机或里程计参考已变化，不能复用旧中断路线的位置目标')
    # The reference must be a current observed pose, never a retained/zero pose.
    now=snapshot.get('captured_monotonic_ns');stamp=base.get('source_stamp_ns')
    if not _finite(now) or not _finite(stamp) or not 0 <= (now-stamp)/1e9 <= .5:
        raise ValueError('当前里程反馈已过期，等待新鲜姿态后再载入')
    targets=document.get('remaining_targets_xyyaw');index=document.get('next_segment_index')
    if (not isinstance(targets,list) or not 1<=len(targets)<=256
            or type(index) is not int or not 0<=index<256):
        raise ValueError('中断路线剩余目标无效')
    points=[];previous=start[:2]
    for target in targets:
        if not isinstance(target,(list,tuple)) or len(target)!=3 or not all(_finite(v) and abs(v)<=1e6 for v in target):
            raise ValueError('中断路线包含无效位置目标')
        # Turn/hold segments repeat XY. Sub-centimetre leftovers cannot become a
        # new short motion segment, and are merged into the next target instead.
        if math.dist(previous,target[:2]) < .015-1e-9:continue
        points.append(list(target[:2]));previous=target[:2]
    if not points:raise ValueError('剩余目标均已到达，没有可恢复的平移路线')
    return make_route_record('继续中断路线',points,snapshot,speed=speed,
        upper_body_cue=document.get('upper_body_cue','none'))


def load_interrupted_route(path,snapshot,*,speed=.05):
    with Path(path).open('rb') as stream:
        raw=stream.read(MAX_BYTES+1)
    if len(raw)>MAX_BYTES:raise ValueError('中断路线文件过大')
    return interrupted_route_record(json.loads(raw),snapshot,speed=speed)


def list_routes(directory):
    routes = []
    for path in sorted(Path(directory).glob('*.json')):
        try:
            record = load_route(path)
            routes.append((record['name'], path))
        except (OSError, ValueError, TypeError):
            continue
    return sorted(routes, key=lambda item: item[0].casefold())
