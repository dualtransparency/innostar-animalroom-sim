#!/usr/bin/env python3
"""直接执行 plan report 中已保存的关节轨迹(不重新规划).

读取 report 的 move_group_result.trajectory, 比对真机当前关节与轨迹起始
(偏差>0.15rad 拒绝), 20ms 重采样后单条 FollowJointTrajectory 下发.
执行期间在 segments 各阶段边界时刻采样 /joint_states, 实测关节值写入
key_node_joint_states；另存全过程 .tracking.jsonl（规划、发送、反馈及事件）.
适用场景: 平台第 7 步真机执行 — 与第 5 步 MuJoCo 预览的轨迹完全一致."""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import queue
import signal
import sys
import threading
import time
from pathlib import Path

import numpy as np
from openarm_real_safety_common import RIGHT_ARM_LIMITS

_REPO_ROOT = Path(__file__).resolve().parents[2]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))
from o6_mapping.execution_sync import EVENT_PREFIX, HandTimingGate, HandTimingError
from o6_mapping.execution_trace import ExecutionTrace
from o6_mapping.collision_policy import phase_collision_is_ignored

# 用户站点包补回(平台后端 PYTHONNOUSERSITE=1)
try:
    import site
    _us = site.getusersitepackages()
    if _us not in sys.path:
        site.addsitedir(_us)
except Exception:
    pass

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from sensor_msgs.msg import JointState

RIGHT_ARM_JOINTS = [f"openarm_right_joint{i}" for i in range(1, 8)]
MAX_VELOCITY_RAD_S = 1.5
MAX_ACCELERATION_RAD_S2 = 3.0
_ACTIVE_GOAL = {"handle": None}
_TRACE = None
_COMPENSATION = None


def _signal_cancel(signum, frame):
    if _COMPENSATION is not None:
        _COMPENSATION.cancel_pending()
    handle = _ACTIVE_GOAL.get("handle")
    if handle is not None:
        try:
            handle.cancel_goal_async()
        except Exception:
            pass
        time.sleep(1.0)
    if _TRACE is not None:
        try:
            _TRACE.close({"ok": False, "interrupted": True, "signal": int(signum)})
        except Exception:
            pass
    os._exit(130)


def _resample_trajectory_fine(points, target_dt=0.02):
    """重采样为 target_dt 间隔的细轨迹, 速度用 np.gradient 重算."""
    if not points:
        return []
    t = np.array([p["time_from_start_s"] for p in points])
    pos = np.array([p["positions"] for p in points])
    n = len(points)
    fine_t = np.arange(t[0], t[-1] + target_dt * 0.5, target_dt)
    fine_pos = np.zeros((len(fine_t), pos.shape[1]))
    for j in range(pos.shape[1]):
        fine_pos[:, j] = np.interp(fine_t, t, pos[:, j])
    fine_vel = np.gradient(fine_pos, target_dt, axis=0)
    fine = []
    for i in range(len(fine_t)):
        fine.append({
            "positions": fine_pos[i].tolist(),
            "velocities": fine_vel[i].tolist(),
            "accelerations": [0.0] * pos.shape[1],
            "time_from_start_s": float(fine_t[i]),
        })
    return fine


def _sha256(path):
    digest = hashlib.sha256()
    with open(path, "rb") as fp:
        for chunk in iter(lambda: fp.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _validate_report(report, report_path, expected_hash=None,
                     manual_collision_review_confirmed=False):
    errors = []
    if expected_hash and _sha256(report_path) != expected_hash:
        errors.append("plan report hash differs from prepared report")
    if report.get("ok") is not True:
        errors.append("plan report is not ok=true")
    if report.get("planning_scene_applied") is not True:
        errors.append("planning scene was not applied")
    gpu = report.get("gpu_collision") or {}
    if gpu.get("available") is not True:
        errors.append("GPU point-cloud collision checker unavailable")
    if gpu.get("target_contact_policy") not in ("allow", "transit_strict_carry_hand_only"):
        errors.append("target obstacle was not retained until hand closing")
    if (report.get("gpu_goal_check") or {}).get("collision_free") is not True:
        errors.append("GPU goal collision check did not pass")
    trajectory_check = report.get("gpu_trajectory_check") or {}
    review_mode = (report.get("collision_review") or {}).get("mode", "automatic")
    if review_mode == "manual":
        if not manual_collision_review_confirmed:
            errors.append("manual collision review requires platform operator confirmation")
        if (report.get("schema_version") != "vlg-plan-v2"
                or report.get("validation_only")
                or report.get("execution_eligible") is not True):
            errors.append("manual review plan is not execution eligible")
        if (report.get("collision_policy") != "strict_grasp_v1"
                or gpu.get("mode") != "strict_saved_target_mesh_and_scene_points"
                or (gpu.get("target_rule") or {}).get("mode") != "strict_grasp_v1"
                or gpu.get("target_contact_policy") != "transit_strict_carry_hand_only"):
            errors.append("manual review requires strict grasp collision policy")
        phase_checks = report.get("strict_phase_checks") or {}
        if (trajectory_check.get("skipped") is not True
                or trajectory_check.get("collision_free") is not None
                or phase_checks.get("skipped") is not True):
            errors.append("manual review report lacks explicit skipped collision checks")
        for phase_name, phase_result in phase_checks.items():
            if phase_collision_is_ignored(report, phase_name):
                continue
            if phase_name not in ("skipped", "reason") and (
                    not isinstance(phase_result, dict)
                    or phase_result.get("collision_free") is not True):
                errors.append(f"strict phase {phase_name} collision check did not pass")
        if (report.get("o6_collision_mesh_count") != 12
                or any((report.get(name) or {}).get("valid") is not True
                       for name in ("moveit_start_check", "moveit_goal_check",
                                    "moveit_trajectory_check"))):
            errors.append("MoveIt O6 collision checks did not pass")
    elif review_mode == "automatic":
        if trajectory_check.get("collision_free") is not True:
            errors.append("GPU trajectory collision check did not pass")
    else:
        errors.append(f"unknown collision review mode: {review_mode!r}")

    move_group = report.get("move_group_result") or {}
    if move_group.get("success") is not True:
        errors.append("MoveIt trajectory result is not successful")
    close_segment = (move_group.get("segments") or {}).get("grasp_close") or {}
    close_angles = close_segment.get("hand_joint_angles") or []
    try:
        close_start = float(close_segment.get("t_start_s"))
        close_end = float(close_segment.get("t_end_s"))
        close_values_ok = all(math.isfinite(float(v)) for v in close_angles)
    except (TypeError, ValueError):
        close_start = close_end = -1.0
        close_values_ok = False
    if (close_segment.get("success") is not True or len(close_angles) != 6
            or not close_values_ok or close_start < 0.0 or close_end <= close_start):
        errors.append("missing or invalid O6 hand-closing hold window")
    trajectory = move_group.get("trajectory") or {}
    joint_names = trajectory.get("joint_names") or []
    points = trajectory.get("points") or []
    if joint_names != RIGHT_ARM_JOINTS:
        errors.append(f"unexpected trajectory joints: {joint_names!r}")
    if len(points) < 2:
        errors.append("trajectory has fewer than two points")

    last_t = -1.0
    for index, point in enumerate(points):
        positions = point.get("positions") or []
        velocities = point.get("velocities") or []
        accelerations = point.get("accelerations") or []
        try:
            t = float(point.get("time_from_start_s"))
            values = [float(v) for v in positions + velocities + accelerations]
        except (TypeError, ValueError):
            errors.append(f"trajectory point {index} contains non-numeric values")
            continue
        if len(positions) != 7 or not all(math.isfinite(v) for v in values + [t]):
            errors.append(f"trajectory point {index} has invalid dimensions or values")
        if index > 0 and t <= last_t:
            errors.append("trajectory timestamps are not strictly increasing")
        last_t = t
        if velocities and max(abs(float(v)) for v in velocities) > MAX_VELOCITY_RAD_S:
            errors.append(f"trajectory point {index} exceeds velocity limit")
        if accelerations and max(abs(float(v)) for v in accelerations) > MAX_ACCELERATION_RAD_S2:
            errors.append(f"trajectory point {index} exceeds acceleration limit")
        for joint_name, value in zip(RIGHT_ARM_JOINTS, positions):
            low, high = RIGHT_ARM_LIMITS[joint_name]
            if not low <= float(value) <= high:
                errors.append(
                    f"trajectory point {index} {joint_name}={float(value):.4f} outside limits")
    if last_t <= 0.0 or last_t > 300.0:
        errors.append(f"invalid trajectory duration: {last_t}")
    if close_end > last_t + 1e-6:
        errors.append("O6 hand-closing window exceeds trajectory duration")
    return errors, joint_names, points


def _wait_joint_state(node, timeout_s=5.0):
    """等待 /joint_states 中包含完整右臂关节."""
    result = {}
    msg_holder = {"msg": None}
    def on_msg(msg):
        msg_holder["msg"] = msg
    sub = node.create_subscription(JointState, "/joint_states", on_msg, 10)
    deadline = time.time() + timeout_s
    while time.time() < deadline and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
        msg = msg_holder["msg"]
        if msg is not None:
            m = {n: v for n, v in zip(msg.name, msg.position)}
            if all(j in m for j in RIGHT_ARM_JOINTS):
                result = {j: m[j] for j in RIGHT_ARM_JOINTS}
                break
    node.destroy_subscription(sub)
    return result


def _extract_key_nodes(report, duration_s):
    """从 plan report 的 segments 提取阶段边界关键节点 [(t_s, [labels])]."""
    segments = ((report.get("move_group_result") or {}).get("segments")) or {}
    nodes = {}
    for seg_name, seg in segments.items():
        if not isinstance(seg, dict):
            continue
        for edge in ("t_start_s", "t_end_s"):
            try:
                t = float(seg.get(edge))
            except (TypeError, ValueError):
                continue
            if not math.isfinite(t) or t < 0.0 or t > duration_s:
                continue
            nodes.setdefault(round(t, 3), []).append(f"{seg_name}.{edge[2:-2]}")
    return sorted(nodes.items())


def _commanded_positions_at(fine_points, t_query):
    """细轨迹在 t_query 时刻的命令位置(逐关节线性插值)."""
    times = np.array([p["time_from_start_s"] for p in fine_points])
    positions = np.array([p["positions"] for p in fine_points])
    t_query = float(min(max(t_query, times[0]), times[-1]))
    return {j: float(np.interp(t_query, times, positions[:, i]))
            for i, j in enumerate(RIGHT_ARM_JOINTS)}


class _JointStateCache:
    """缓存最近一帧完整右臂 /joint_states 及其接收时刻."""

    def __init__(self, node):
        self._latest = None
        self._sub = node.create_subscription(
            JointState, "/joint_states", self._on_msg, qos_profile_sensor_data)

    def _on_msg(self, msg):
        if _TRACE is not None:
            _TRACE.capture("joint_state", msg)
        m = {n: v for n, v in zip(msg.name, msg.position)}
        if all(j in m for j in RIGHT_ARM_JOINTS):
            self._latest = (time.time(), {j: float(m[j]) for j in RIGHT_ARM_JOINTS})

    def latest(self):
        return self._latest

    def destroy(self, node):
        node.destroy_subscription(self._sub)


def _record_node_sample(samples, t_node, labels, frame,
                        commanded_map, frame_ref_wall, post_goal=False):
    """记录单个关键节点的实测/命令/偏差."""
    entry = {"labels": labels, "trajectory_time_s": t_node}
    if post_goal:
        entry["post_goal"] = True
    if frame is None:
        entry["error"] = "no joint state frame"
        samples[t_node] = entry
        return
    recv_wall, measured = frame
    entry["frame_lag_s"] = round(recv_wall - frame_ref_wall, 3)
    entry["measured"] = measured
    entry["commanded"] = commanded_map
    entry["max_abs_delta_rad"] = round(
        max(abs(commanded_map[j] - measured[j]) for j in RIGHT_ARM_JOINTS), 5)
    samples[t_node] = entry


def _run_main():
    global _TRACE, _COMPENSATION
    parser = argparse.ArgumentParser(description="Execute trajectory from plan report")
    parser.add_argument("--report", type=Path, required=True, help="Plan report JSON path")
    parser.add_argument("--output", type=Path, help="Execution report output path")
    parser.add_argument("--max-start-delta", type=float, default=0.15,
                        help="Max joint delta between trajectory start and current robot")
    parser.add_argument("--velocity-scaling", type=float, default=0.05)
    parser.add_argument("--expected-report-sha256")
    parser.add_argument("--hand-sync-id", help="Platform execution ID for controller-clock hand synchronization")
    parser.add_argument("--confirm-real-motion", action="store_true")
    parser.add_argument("--manual-collision-review-confirmed", action="store_true",
                        help="Set only after the platform operator reviewed the trajectory")
    parser.add_argument("--compensation-mode", choices=("off", "shadow", "closed_loop"), default="off")
    parser.add_argument("--compensation-model-sha256")
    args = parser.parse_args()

    if not args.confirm_real_motion:
        print("ERROR: real motion requires --confirm-real-motion", file=sys.stderr)
        return 2

    # 读取 plan report
    report = json.loads(args.report.read_text())
    validation_errors, joint_names, raw_points = _validate_report(
        report, args.report, args.expected_report_sha256,
        manual_collision_review_confirmed=args.manual_collision_review_confirmed)
    if validation_errors:
        result = {"ok": False, "error": "unsafe plan report",
                  "validation_errors": validation_errors}
        if args.output:
            args.output.write_text(json.dumps(result))
        print(json.dumps(result))
        return 1

    report_out = {
        "ok": False,
        "mode": "execute_report_trajectory",
        "report_source": str(args.report),
        "trajectory_points": len(raw_points),
        "total_duration_s": raw_points[-1].get("time_from_start_s", 0),
        "start_joint_state": report.get("start_joint_state"),
    }

    sync_gate = None
    sync_acks = queue.Queue()
    feedback_info = {}
    if args.hand_sync_id:
        close = report['move_group_result']['segments']['grasp_close']
        sync_gate = HandTimingGate(args.hand_sync_id, close['t_start_s'], close['t_end_s'])
        report_out['hand_sync'] = {'timing_source': 'controller_desired_time_from_start',
                                   'planned_close_time_s': sync_gate.start,
                                   'planned_close_end_s': sync_gate.end}

    def on_controller_feedback(message):
        if _COMPENSATION is not None:
            _COMPENSATION.observe(message.feedback)
        if _TRACE is not None:
            _TRACE.capture("feedback", message.feedback)
        if sync_gate is None or sync_gate.acknowledged:
            return
        try:
            feedback = message.feedback
            stamp = feedback.desired.time_from_start
            reference_s = float(stamp.sec) + float(stamp.nanosec) * 1e-9
            sync_gate.observe(reference_s, time.monotonic())
            feedback_info.setdefault('first_feedback_at', time.time())
            actual = np.asarray(feedback.actual.positions, dtype=float)
            desired = np.asarray(feedback.desired.positions, dtype=float)
            if actual.shape == desired.shape == (7,) and np.isfinite(actual).all() and np.isfinite(desired).all():
                feedback_info['actual_joint_error_rad'] = float(np.max(np.abs(actual - desired)))
        except Exception as exc:
            feedback_info['error'] = f'{type(exc).__name__}: {exc}'

    def read_hand_acknowledgements():
        try:
            for line in sys.stdin:
                sync_acks.put(json.loads(line))
            sync_acks.put({'error': 'platform hand synchronization pipe closed'})
        except Exception as exc:
            sync_acks.put({'error': f'invalid hand acknowledgement: {exc}'})

    rclpy.init()
    node = rclpy.create_node("execute_report_traj")

    # 读取真机当前关节
    current = _wait_joint_state(node, timeout_s=5.0)
    if not current:
        report_out["error"] = "failed to read /joint_states"
        if args.output:
            args.output.write_text(json.dumps(report_out))
        print(json.dumps(report_out))
        node.destroy_node(); rclpy.shutdown()
        return 1
    report_out["robot_joint_state"] = current

    # 比对起始位
    traj_start = {n: p for n, p in zip(joint_names, raw_points[0]["positions"])}
    deltas = {j: abs(traj_start.get(j, 0) - current.get(j, 0)) for j in RIGHT_ARM_JOINTS}
    max_delta = max(deltas.values())
    report_out["start_delta_max"] = round(max_delta, 4)
    if max_delta > args.max_start_delta:
        report_out["error"] = (f"robot start position differs from trajectory start "
                               f"by {max_delta:.3f} rad (max {args.max_start_delta}). "
                               f"Move robot to match or re-plan.")
        if args.output:
            args.output.write_text(json.dumps(report_out))
        print(json.dumps(report_out))
        node.destroy_node(); rclpy.shutdown()
        return 1

    # 20ms 重采样
    fine_points = _resample_trajectory_fine(raw_points, target_dt=0.02)
    report_out["fine_points"] = len(fine_points)
    fine_max_velocity = max(
        abs(float(v)) for point in fine_points for v in point["velocities"])
    report_out["fine_max_velocity_rad_s"] = fine_max_velocity
    if fine_max_velocity > MAX_VELOCITY_RAD_S:
        report_out["error"] = (
            f"resampled trajectory velocity {fine_max_velocity:.3f} rad/s exceeds "
            f"{MAX_VELOCITY_RAD_S:.3f} rad/s")
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(json.dumps(report_out, indent=1))
        print(json.dumps(report_out))
        node.destroy_node(); rclpy.shutdown()
        return 1

    # 构建 JointTrajectory 消息
    traj_msg = JointTrajectory()
    traj_msg.joint_names = list(joint_names)
    for pt in fine_points:
        jp = JointTrajectoryPoint()
        jp.positions = [float(v) for v in pt["positions"]]
        jp.velocities = [float(v) for v in pt.get("velocities", [0.0] * len(joint_names))]
        jp.accelerations = [0.0] * len(joint_names)
        tfs = float(pt.get("time_from_start_s", 0.0))
        jp.time_from_start = Duration(sec=int(tfs), nanosec=int((tfs % 1.0) * 1e9))
        traj_msg.points.append(jp)

    def make_compensated_message(points, stamp):
        msg = JointTrajectory()
        msg.header.stamp = stamp
        msg.joint_names = list(joint_names)
        for p in points:
            jp = JointTrajectoryPoint()
            jp.positions = list(p['positions'])
            jp.velocities = list(p['velocities'])
            jp.accelerations = list(p['accelerations'])
            ns = round(p['time_from_start_s'] * 1e9)
            jp.time_from_start = Duration(sec=ns // 10**9, nanosec=ns % 10**9)
            msg.points.append(jp)
        return msg

    if args.compensation_mode != 'off':
        from compensation_runtime import RollingRuntime
        from o6_mapping.joint_compensation import model_digest
        hand_path = args.output.parent / 'hand_plan.json'
        hand_plan = json.loads(hand_path.read_text()) if hand_path.exists() else None
        _COMPENSATION = RollingRuntime(args.compensation_mode, args.compensation_model_sha256,
            node, report, fine_points, raw_points,
            [RIGHT_ARM_LIMITS[j] for j in RIGHT_ARM_JOINTS], hand_plan)
        report_out['joint_compensation'] = model_digest(args.compensation_mode)

    # 下发 FollowJointTrajectory
    signal.signal(signal.SIGTERM, _signal_cancel)
    signal.signal(signal.SIGINT, _signal_cancel)

    action_client = ActionClient(node, FollowJointTrajectory,
                                  "/right_joint_trajectory_controller/follow_joint_trajectory")
    if not action_client.wait_for_server(timeout_sec=20.0):
        report_out["error"] = "follow_joint_trajectory action server unavailable"
        if args.output:
            args.output.write_text(json.dumps(report_out))
        print(json.dumps(report_out))
        node.destroy_node(); rclpy.shutdown()
        return 1

    goal_msg = FollowJointTrajectory.Goal()
    goal_msg.trajectory = traj_msg

    if args.output is None:
        raise ValueError("full trajectory recording requires --output")
    _TRACE = ExecutionTrace(args.output, report, joint_names, raw_points, traj_msg, _sha256(args.report))
    report_out["tracking_log"] = str(_TRACE.path)
    if _COMPENSATION is not None:
        _TRACE.write('compensation_config', report_out['joint_compensation'])

    def callback_for_generation(generation):
        def observe(message):
            if _COMPENSATION is None or _COMPENSATION.accepts_feedback(generation, message.feedback):
                on_controller_feedback(message)
        return observe
    state_cache = _JointStateCache(node)
    _TRACE.write("goal_sent", {"execution_id": args.hand_sync_id})
    if _COMPENSATION is not None:
        _TRACE.start_async()
    # Stamp after pre-send trace writes/fsyncs; replacements retain this origin.
    if _COMPENSATION is not None:
        traj_msg.header.stamp = node.get_clock().now().to_msg()
    report_out['goal_sent_at'] = time.time()
    send_future = action_client.send_goal_async(
        goal_msg, feedback_callback=callback_for_generation(0))
    rclpy.spin_until_future_complete(node, send_future, timeout_sec=10.0)
    goal_handle = send_future.result()
    if goal_handle is None or not goal_handle.accepted:
        report_out["error"] = "trajectory goal rejected by controller"
        report_out["tracking_summary"] = _TRACE.close(report_out)
        _TRACE = None
        state_cache.destroy(node)
        if args.output:
            args.output.write_text(json.dumps(report_out))
        print(json.dumps(report_out))
        node.destroy_node(); rclpy.shutdown()
        return 1

    _ACTIVE_GOAL["handle"] = goal_handle
    accepted_monotonic = time.monotonic()
    if _COMPENSATION is not None:
        _COMPENSATION.initial_goal_accepted(accepted_monotonic)
    report_out['controller_goal_accepted_at'] = time.time()
    _TRACE.write('goal_accepted', ({
        'trajectory_header_sec': traj_msg.header.stamp.sec,
        'trajectory_header_nanosec': traj_msg.header.stamp.nanosec,
    } if _COMPENSATION is not None else {}))
    if sync_gate is not None:
        threading.Thread(target=read_hand_acknowledgements, daemon=True,
                         name='hand-sync-ack').start()

    # 关键节点采样: 在各段边界时刻采一帧实测 /joint_states
    duration_s = float(raw_points[-1]["time_from_start_s"])
    key_nodes = _extract_key_nodes(report, duration_s)
    samples = {}
    settle_s = 0.1      # 边界后等待机械臂稳定的延时
    stall_s = 2.0       # 无新鲜帧时最多再等
    max_wait_s = 300.0

    result_future = goal_handle.get_result_async()
    exec_start_wall = time.time()
    deadline = exec_start_wall + max_wait_s
    while rclpy.ok() and (not result_future.done() or
            (_COMPENSATION is not None and _COMPENSATION.pending is not None)) and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
        if _COMPENSATION is not None:
            try:
                goal_handle, result_future = _COMPENSATION.tick(node, action_client,
                    goal_handle, result_future, goal_msg, make_compensated_message,
                    callback_for_generation, _TRACE)
                _ACTIVE_GOAL['handle'] = goal_handle
            except Exception as exc:
                report_out['compensation_error'] = f'{type(exc).__name__}: {exc}'
                _COMPENSATION.cancel_pending()
                cancel_future = goal_handle.cancel_goal_async()
                rclpy.spin_until_future_complete(node, cancel_future, timeout_sec=2.)
                break
        if _TRACE.error:
            report_out['recording_error'] = _TRACE.error
            cancel_future = goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancel_future, timeout_sec=2.0)
            break
        if sync_gate is not None and not sync_gate.acknowledged:
            try:
                now = time.monotonic()
                if feedback_info.get('error'):
                    raise HandTimingError(feedback_info['error'])
                if (sync_gate.reference_s is None and now - accepted_monotonic >
                        min(2.0, max(.05, sync_gate.end - .1))):
                    raise HandTimingError('no controller trajectory feedback; refusing timed closure')
                while not sync_acks.empty():
                    reply = sync_acks.get_nowait()
                    sync_gate.acknowledge(reply, now)
                    report_out['hand_sync']['acknowledgement'] = reply
                    _TRACE.write('hand_acknowledgement', {'data': reply})
                event = sync_gate.poll(now)
                if event is not None:
                    event['actual_joint_error_rad'] = feedback_info.get('actual_joint_error_rad')
                    event['emitted_at'] = time.time()
                    report_out['hand_sync']['close_event'] = event
                    _TRACE.write('hand_close', {'data': event})
                    print(EVENT_PREFIX + json.dumps(event), flush=True)
            except Exception as exc:
                report_out['hand_timing_error'] = f'{type(exc).__name__}: {exc}'
                cancel_future = goal_handle.cancel_goal_async()
                rclpy.spin_until_future_complete(node, cancel_future, timeout_sec=2.0)
                report_out['hand_sync']['cancel_requested'] = True
                break
        elapsed = time.time() - exec_start_wall
        for t_node, labels in key_nodes:
            if t_node in samples or elapsed < t_node + settle_s:
                continue
            node_wall = exec_start_wall + t_node
            frame = state_cache.latest()
            stale_frame = frame is None or frame[0] < node_wall - 0.25
            if stale_frame and elapsed < t_node + settle_s + stall_s:
                continue
            _record_node_sample(samples, t_node, labels, frame,
                                _commanded_positions_at(fine_points, t_node), node_wall)
    if _COMPENSATION is not None:
        if (_COMPENSATION.pending is not None or report_out.get('hand_timing_error')
                or report_out.get('recording_error') or report_out.get('compensation_error')
                or time.time() >= deadline):
            _COMPENSATION.cancel_pending()
            goal_handle.cancel_goal_async()
            # Drain an in-flight acceptance so its cancellation is sent before
            # destroying ROS clients. Never leave a replacement behind on abort.
            if _COMPENSATION.pending is not None:
                rclpy.spin_until_future_complete(node, _COMPENSATION.pending[0], timeout_sec=1.)
                _COMPENSATION.cancel_pending()
            rclpy.spin_once(node, timeout_sec=.05)
        report_out['joint_compensation'].update(
            proposed_updates=_COMPENSATION.proposed, applied_updates=_COMPENSATION.applied,
            skipped_updates=_COMPENSATION.skipped, max_compute_s=_COMPENSATION.max_compute_s,
            effect_status='applied' if _COMPENSATION.applied else 'no_updates_applied')
        # No feasible/on-time update is not a failed robot execution.
        _COMPENSATION.close()
    state_cache.destroy(node)

    # goal 提前结束/超时的未采样节点用最新帧补采
    final_frame = state_cache.latest()
    for t_node, labels in key_nodes:
        if t_node not in samples:
            _record_node_sample(samples, t_node, labels, final_frame,
                                _commanded_positions_at(fine_points, t_node),
                                exec_start_wall + t_node, post_goal=True)
    if key_nodes:
        report_out["key_node_joint_states"] = [
            samples[t] for t in sorted(samples)]

    rclpy.spin_until_future_complete(node, result_future, timeout_sec=1.0)

    if result_future.done():
        exec_result = result_future.result().result
        report_out["execution_result"] = {
            "error_code": int(exec_result.error_code),
            "error_string": str(exec_result.error_string),
        }
        report_out["ok"] = int(exec_result.error_code) == 0 and not report_out.get('hand_timing_error')
    else:
        report_out["error"] = "timed out waiting for trajectory result"
        try:
            goal_handle.cancel_goal_async()
        except Exception:
            pass

    if sync_gate is not None:
        report_out['hand_sync']['acknowledged'] = sync_gate.acknowledged
        report_out['hand_sync']['first_feedback_at'] = feedback_info.get('first_feedback_at')
        if not sync_gate.acknowledged:
            report_out['ok'] = False
            report_out.setdefault('error', report_out.get('hand_timing_error')
                                  or 'trajectory ended without synchronized hand closure')

    _ACTIVE_GOAL["handle"] = None
    if _TRACE.error:
        report_out['recording_error'] = _TRACE.error
    if report_out.get('recording_error') or report_out.get('compensation_error'):
        report_out['ok'] = False
        report_out.setdefault('error', report_out.get('compensation_error') or report_out.get('recording_error'))
    report_out['tracking_summary'] = _TRACE.close(report_out)
    if report_out['tracking_summary']['recording_error']:
        report_out['recording_error'] = report_out['tracking_summary']['recording_error']
        report_out['ok'] = False
    _TRACE = None
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report_out, indent=1))
    print(json.dumps({k: v for k, v in report_out.items()
                      if k not in ("robot_joint_state", "key_node_joint_states")}))

    node.destroy_node()
    rclpy.shutdown()
    return 0 if report_out.get("ok") else 1


def main():
    global _TRACE, _COMPENSATION
    _TRACE = None
    _COMPENSATION = None
    try:
        return _run_main()
    except BaseException as exc:
        if _COMPENSATION is not None:
            _COMPENSATION.cancel_pending()
        handle = _ACTIVE_GOAL.get("handle")
        if handle is not None:
            try:
                handle.cancel_goal_async()
            except Exception:
                pass
        if _TRACE is not None:
            _TRACE.close({"ok": False, "error": f"{type(exc).__name__}: {exc}"})
            _TRACE = None
        raise
    finally:
        if _COMPENSATION is not None:
            _COMPENSATION.close()


if __name__ == "__main__":
    raise SystemExit(main())
