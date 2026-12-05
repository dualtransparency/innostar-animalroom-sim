#!/usr/bin/env python3
"""Apply a calibrated table planning scene and run MoveIt plan/execute safely."""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

# 平台后端进程环境带 PYTHONNOUSERSITE=1, 会禁用 ~/.local 用户站点包,
# 而 mujoco/openpyxl(O6 手碰撞体 FK 与标定表查表依赖)装在用户站点包。
# 这里补回用户站点目录, 保证从平台任意链路(执行/单候选/pipeline)启动本脚本都可用。
try:
    import site

    _user_site = site.getusersitepackages()
    if _user_site not in sys.path:
        site.addsitedir(_user_site)
except Exception:
    pass

import numpy as np

_VLG_ROOT = Path(__file__).resolve().parents[2]
if str(_VLG_ROOT) not in sys.path:
    sys.path.insert(0, str(_VLG_ROOT))

from o6_mapping.frames import normalize_result, resolve_transform, link7_to_tcp
from openarm_real_safety_common import (
    DEFAULT_OUTPUT_DIR,
    DEFAULT_POINTCLOUD,
    DEFAULT_TRANSFORM,
    RIGHT_ARM_JOINTS,
    joint_state_subscription_qos,
    current_time_s,
    load_result,
    load_transform,
    obstacle_boxes_from_points,
    point_inside_box_table,
    quaternion_xyzw_from_wxyz,
    read_ply_points_and_colors,
    table_box_from_points,
    write_json,
)


# Temporary operator policy: collision validation stops when closing starts.
# Set True to restore closing-sweep and lift collision checks together.
_POST_GRASP_COLLISION_CHECKS_ENABLED = False


class _SceneOnlyComplete(Exception):
    pass


def _pose_msg(position, quat_xyzw):
    from geometry_msgs.msg import Pose

    pose = Pose()
    pose.position.x = float(position[0])
    pose.position.y = float(position[1])
    pose.position.z = float(position[2])
    pose.orientation.x = float(quat_xyzw[0])
    pose.orientation.y = float(quat_xyzw[1])
    pose.orientation.z = float(quat_xyzw[2])
    pose.orientation.w = float(quat_xyzw[3])
    return pose



def _resample_trajectory_fine(points, target_dt=0.02):
    """将粗轨迹重采样为细轨迹(默认20ms), 供 ros2_control splines 平滑执行.

    速度由重采样后位置的有限差分重算(np.gradient: 内部中央差分, 端点单侧差分).
    GetCartesianPath 返回的解速度全为零, 沿用原值会让 JTC 把每个点当驻停目标,
    电机以50Hz加减速追踪产生高频振荡; 差分速度与位置斜率一致, 同时消除段间接缝
    的速度跳变."""
    if not points or len(points) < 2:
        return list(points or [])
    import numpy as np
    times = np.array([float(p["time_from_start_s"]) for p in points])
    n_joints = len(points[0].get("positions", []))
    if n_joints == 0 or not np.all(np.isfinite(times)):
        return list(points)
    positions = np.array([p["positions"] for p in points], dtype=np.float64)

    t_start, t_end = float(times[0]), float(times[-1])
    if not np.isfinite(t_end - t_start) or t_end <= t_start:
        return list(points)
    fine_times = np.arange(t_start, t_end + target_dt / 2, target_dt)
    if fine_times[-1] < t_end:
        fine_times = np.append(fine_times, t_end)
    fine_times = np.clip(fine_times, t_start, t_end)  # 防 np.arange 浮点误差越界
    fine_pos = np.zeros((len(fine_times), n_joints))
    for j in range(n_joints):
        fine_pos[:, j] = np.interp(fine_times, times, positions[:, j])

    fine_vel = (np.gradient(fine_pos, fine_times, axis=0)
                if len(fine_times) > 1 else np.zeros_like(fine_pos))

    fine_points = []
    for i in range(len(fine_times)):
        fine_points.append({
            "positions": [float(v) for v in fine_pos[i]],
            "velocities": [float(v) for v in fine_vel[i]],
            "accelerations": [0.0] * n_joints,
            "time_from_start_s": float(fine_times[i]),
        })
    return fine_points


# O6 手碰撞体: 12 节独立凸包 mesh(由修复版模型 openarm_v10_bimanual_dual_o6_rightmirror_rot70
# 的镜像顶点生成, 坐标系与 geom 装配严格同源). 按预闭合手姿(标定表: 抓型+宽度+3cm)做 FK
# 得到各节 geom 位姿, 以 attached collision object 挂到 openarm_right_link7 →
# 碰撞检查随臂运动、真实手形(镜像+70°安装)、随抓取宽度变化的预闭合手姿.
_O6_MJCF_PATH = _VLG_ROOT / "resources" / "o6" / "openarm_v10_bimanual_dual_o6_rightmirror_rot70.xml"
_O6_COLLISION_STL_DIR = _VLG_ROOT / "resources" / "o6" / "collision"
_O6_MJ_CACHE: dict = {}
_O6_STL_CACHE: dict = {}


def _gpu_table_surface_points(points_table, table, z_tolerance_m=0.005,
                              max_points=500):
    """Use the same trimmed table footprint for GPU and MoveIt collision."""
    points = np.asarray(points_table, dtype=np.float64)
    finite = np.isfinite(points).all(axis=1)
    surface = points[finite & (np.abs(points[:, 2]) < float(z_tolerance_m))]
    before_trim = len(surface)

    xy_low = np.asarray(table["xy_low"], dtype=np.float64)
    xy_high = np.asarray(table["xy_high"], dtype=np.float64)
    inside = (
        (surface[:, 0] >= xy_low[0]) & (surface[:, 0] <= xy_high[0])
        & (surface[:, 1] >= xy_low[1]) & (surface[:, 1] <= xy_high[1])
    )
    surface = surface[inside]
    after_trim = len(surface)
    if len(surface) > int(max_points):
        sample_indices = np.linspace(
            0, len(surface) - 1, int(max_points)
        ).round().astype(np.int64)
        surface = surface[sample_indices]

    return surface, {
        "z_tolerance_m": float(z_tolerance_m),
        "surface_points_before_xy_trim": int(before_trim),
        "surface_points_after_xy_trim": int(after_trim),
        "sampled_points": int(len(surface)),
        "xy_low": xy_low.tolist(),
        "xy_high": xy_high.tolist(),
        "robot_side_trim": table.get("robot_side_trim"),
    }

_O6_MESH_GEOMS = [
    ("right_hand_rot70", "hand_base_link_r"),                        # 手掌(挂在 70° wrapper 上)
    ("openarm_right_thumb_metacarpals_base2", "thumb_metacarpals_base2_r"),
    ("openarm_right_thumb_metacarpals", "thumb_metacarpals_r"),
    ("openarm_right_thumb_distal", "thumb_distal_r"),
    ("openarm_right_index_proximal", "index_proximal_r"),
    ("openarm_right_index_distal", "index_distal_r"),
    ("openarm_right_middle_proximal", "middle_proximal_r"),
    ("openarm_right_middle_distal", "middle_distal_r"),
    ("openarm_right_ring_proximal", "ring_proximal_r"),
    ("openarm_right_ring_distal", "ring_distal_r"),
    ("openarm_right_pinky_proximal", "pinky_proximal_r"),
    ("openarm_right_pinky_distal", "pinky_distal_r"),
]


def _read_binary_stl(path):
    """二进制 STL → (去重顶点 Nx3, 面索引 Mx3)."""
    import struct

    if str(path) in _O6_STL_CACHE:
        return _O6_STL_CACHE[str(path)]
    data = path.read_bytes()
    n = struct.unpack("<I", data[80:84])[0]
    arr = np.frombuffer(data[84:84 + 50 * n], dtype=np.uint8).reshape(n, 50)
    tris = arr[:, 12:48].copy().view("<f4").reshape(n, 3, 3).astype(np.float64)
    verts, inverse = np.unique(tris.reshape(-1, 3), axis=0, return_inverse=True)
    faces = inverse.reshape(n, 3)
    _O6_STL_CACHE[str(path)] = (verts, faces)
    return verts, faces


# 标定表不可用时的默认预闭合手姿(11 关节, 含 cmc_yaw 取反与 mimic)
_O6_PRESHAPE_FALLBACK = {
    "openarm_right_thumb_cmc_pitch": 0.20,
    "openarm_right_thumb_cmc_yaw": -0.30,
    "openarm_right_thumb_ip": 0.20 * 2.29,
    "openarm_right_index_mcp_pitch": 0.40,
    "openarm_right_index_dip": 0.40 * 0.89,
    "openarm_right_middle_mcp_pitch": 0.40,
    "openarm_right_middle_dip": 0.40 * 0.89,
    "openarm_right_ring_mcp_pitch": 0.40,
    "openarm_right_ring_dip": 0.40 * 0.89,
    "openarm_right_pinky_mcp_pitch": 0.40,
    "openarm_right_pinky_dip": 0.40 * 0.89,
}

# 各抓型的参与指尖 body(源自 o6_grasp_types.json active_fingers, 顺序按标定表 sheet 序)
_O6_GRASP_TIP_BODIES = {
    1: ("thumb_distal", "index_distal"),                                    # Ring
    2: ("thumb_distal", "index_distal", "middle_distal"),                   # Prismatic_2_Finger
    3: ("thumb_distal", "index_distal", "middle_distal", "ring_distal"),    # Prismatic_3_Finger
    4: ("thumb_distal", "index_distal", "middle_distal", "ring_distal", "pinky_distal"),  # Large_Diameter
    5: ("thumb_distal", "index_distal", "middle_distal", "ring_distal", "pinky_distal"),  # Medium_Wrap
    6: ("thumb_distal", "index_distal", "middle_distal"),                   # Tripod
    7: ("thumb_distal", "index_distal", "middle_distal", "ring_distal"),    # Sphere_3_Finger
    8: ("thumb_distal", "middle_distal", "ring_distal"),                    # Distal_Type
}


def _o6_tip_contact_point(model, data, distal_body_name):
    """指尖接触点: distal mesh 沿 proximal→distal 方向最远 8% 顶点的质心(指腹前部)."""
    import mujoco

    bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"openarm_right_{distal_body_name}")
    prox = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"openarm_right_{distal_body_name.replace('_distal', '_proximal')}")
    direction = data.xpos[bid] - data.xpos[prox]
    direction = direction / max(np.linalg.norm(direction), 1e-9)
    point = data.xpos[bid].copy()
    for g in range(model.body_geomadr[bid], model.body_geomadr[bid] + model.body_geomnum[bid]):
        mesh_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_MESH, model.geom_dataid[g])
        if mesh_name and mesh_name.endswith("_r"):
            from o6_mapping.hand_geometry import mujoco_mesh
            verts, _faces = mujoco_mesh(model, mesh_name)
            verts = np.unique(verts.astype(np.float64), axis=0)
            world = verts @ data.geom_xmat[g].reshape(3, 3).T + data.geom_xpos[g]
            proj = world @ direction
            point = world[proj >= np.percentile(proj, 92)].mean(axis=0)
            break
    return point


def _o6_contact_center_offset(preshape_angles, grasp_type):
    """抓取接触中心(参与指尖接触点的质心)相对 TCP 的偏移, 在 link7/URDF-TCP 系表示.

    模型预测的抓取点是物体被夹持的中心 → 规划目标应为"接触中心到达抓取点",
    即 TCP 目标 = 抓取点 − R_link7 · d (注意: 偏移在 link7 系, 必须用 R7 旋转,
    不能用 VLG 手部姿态旋转 — 手部系相对 link7 系有 wrapper 旋转).
    坐标系: MuJoCo 与 URDF 的 link7 系一致(全零位世界姿态均为 Rx180, TF 实证),
    且 URDF TCP = link7 + z·0.2025(纯平移, 0.18 手部链 + 0.0225 安装偏移) → MuJoCo link7 系下的偏移即 TCP 系偏移."""
    import mujoco

    model, data = _o6_mj_model()
    for name, angle in preshape_angles.items():
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if jid >= 0:
            lo, hi = model.jnt_range[jid]
            data.qpos[model.jnt_qposadr[jid]] = float(np.clip(angle, lo, hi))
    mujoco.mj_forward(model, data)
    tips = [_o6_tip_contact_point(model, data, b) for b in _O6_GRASP_TIP_BODIES.get(int(grasp_type), _O6_GRASP_TIP_BODIES[5])]
    cc = np.mean(tips, axis=0)
    l7 = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "openarm_right_link7")
    cc_l7 = data.xmat[l7].reshape(3, 3).T @ (cc - data.xpos[l7])
    return cc_l7 - link7_to_tcp()


_O6_WRAPPER_R_CACHE: np.ndarray | None = None


# 各抓型的物理对握轴(拇指尖→其余指尖质心, 手部系, 预闭合 width+3cm@57.6mm 实测).
# VLG 抓取帧为平行夹爪定义(闭合=第1列y), 而 O6 拟人手的捏取开口沿手部 -z 方向,
# 两者相差 ~70° — 姿态投影的质量判断须用本表(按抓型的"安装方向修正"),
# 否则会选出"指尖一上一下"的近垂直闭合姿态(仰角 60-74°, 抓取几何退化).
_O6_OPPOSITION_AXES = {
    1: [-0.1715, -0.3309, -0.9279],  # Ring(拇+食)
    2: [-0.1420, -0.3453, -0.9277],  # Prismatic_2_Finger
    3: [-0.0610, -0.3920, -0.9179],  # Prismatic_3_Finger
    4: [0.0201, -0.4231, -0.9059],   # Large_Diameter
    5: [0.2397, -0.4938, -0.8359],   # Medium_Wrap
    6: [0.6594, -0.3802, -0.6486],   # Tripod
    7: [0.4655, -0.5018, -0.7291],   # Sphere_3_Finger
    8: [0.0660, -0.4053, -0.9118],   # Distal_Type
}
# 对握轴仰角阈值: 意图 ≤45°, 取 40° 留 ~15° 判断余量(宽度敏感 ~13° + 手姿态差 ~10°)
_O6_CLOSING_ELEVATION_LIMIT_DEG = 40.0


def _o6_opposition_axis(grasp_type):
    """按抓型取物理对握轴(手部系单位向量), 未知抓型回退 Medium_Wrap(5)."""
    v = np.asarray(_O6_OPPOSITION_AXES.get(int(grasp_type), _O6_OPPOSITION_AXES[5]), dtype=np.float64)
    return v / np.linalg.norm(v)


def _closing_axis_elevation_deg(R_hand, opposition_local):
    """物理对握轴在世界系下与水平面的夹角(度)."""
    w = np.asarray(R_hand, dtype=np.float64) @ np.asarray(opposition_local, dtype=np.float64)
    return float(np.degrees(np.arcsin(np.clip(abs(w[2]), 0.0, 1.0))))


def _o6_wrapper_rotation():
    """link7 → 手部坐标系(right_hand_rot70 wrapper)的固定旋转 R70.

    MuJoCo 模型中 O6 手通过 right_hand_rot70 wrapper(绕Z 70°, pos=0)挂在 link7 上,
    而 VLG 抓取姿态在手部坐标系下. 统一口径:
      R_link7(URDF TCP/IK 用) = R_vlg(手部) @ R70⁻¹
    FK 采样同理记录手部系姿态(R7@R70) 与 VLG 同系比较."""
    global _O6_WRAPPER_R_CACHE
    if _O6_WRAPPER_R_CACHE is None:
        import mujoco

        model, _data = _o6_mj_model()
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "right_hand_rot70")
        if bid < 0:
            raise RuntimeError("MuJoCo 模型缺少 right_hand_rot70 wrapper body")
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, np.asarray(model.body_quat[bid], dtype=np.float64))
        _O6_WRAPPER_R_CACHE = R.reshape(3, 3)
    return _O6_WRAPPER_R_CACHE


def _hand_to_link7_rotation(R_hand):
    """手部坐标系姿态(VLG/投影结果) → link7(URDF TCP) 姿态: R7 = R_hand @ R70⁻¹."""
    return np.asarray(R_hand, dtype=np.float64) @ _o6_wrapper_rotation().T


def _o6_calibrated_pose(grasp_pos, grasp_frame_R, width_m, grasp_type):
    """Map ContactGraspNet grasp frame to O6 TCP and wrapper-hand poses."""
    from o6_mapping.se3_calibration import grasp_pose_to_tcp

    mapped = grasp_pose_to_tcp(
        grasp_pos, grasp_frame_R, float(width_m), int(grasp_type)
    )
    R7 = np.asarray(mapped["tcp_rotation_world"], dtype=np.float64)
    mapped["hand_rotation_world"] = R7 @ _o6_wrapper_rotation()
    mapped["contact_center_offset_tcp"] = np.asarray(
        mapped["tcp_to_grasp_translation_m"], dtype=np.float64
    )
    return mapped


# ---- GPU FK 流形库: 批量正运动学 + 位姿近邻查询(torch CUDA, 不可用回退 CPU) ----
# 用途: ① 替代 CPU 逐样本 FK 循环(50K 8.4s → 200K <1s, ~150×)
#       ② IK 可达性筛查(库中无近邻位姿 → 直接判不可达, 免 KDL 2s×4 超时)
_FK_BANK_CACHE: dict = {}


def _fk_screw_constants():
    """从 MuJoCo 模型零位提取 7 关节螺旋轴(世界系) + link7/wrapper 零位姿态(PoE 常量)."""
    import mujoco

    model, data = _o6_mj_model()
    jids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"openarm_right_joint{i+1}") for i in range(7)]
    for jid in jids:
        data.qpos[model.jnt_qposadr[jid]] = 0.0
    mujoco.mj_forward(model, data)
    axes, points = [], []
    for jid in jids:
        bid = model.jnt_bodyid[jid]
        Rb = data.xmat[bid].reshape(3, 3)
        axes.append(Rb @ np.asarray(model.jnt_axis[jid], dtype=np.float64))
        points.append(data.xpos[bid] + Rb @ np.asarray(model.jnt_pos[jid], dtype=np.float64))
    l7 = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "openarm_right_link7")
    return {
        "axes": np.stack(axes),        # (7,3) 关节轴(世界系, 零位)
        "points": np.stack(points),    # (7,3) 轴上一点(世界系, 零位)
        "R7_0": data.xmat[l7].reshape(3, 3).copy(),
        "p7_0": data.xpos[l7].copy(),
        "R70": _o6_wrapper_rotation(),
        "lo": np.array([model.jnt_range[j][0] for j in jids]),
        "hi": np.array([model.jnt_range[j][1] for j in jids]),
    }


def _fk_bank(n=1000000, seed=0):
    """GPU FK 样本库(进程内缓存): 随机关节角 → TCP 位置 + 手部系姿态 + 关节角.

    PoE(指数积)批量 FK, torch CUDA 上全并行; 建库时与 MuJoCo FK 抽样校验
    (位置<1mm/姿态<0.1° 否则抛错). torch/CUDA 不可用返回 None(调用方回退 CPU)."""
    global _FK_BANK_CACHE
    if _FK_BANK_CACHE.get("n") == n:
        return _FK_BANK_CACHE.get("bank")
    try:
        import torch

        if not torch.cuda.is_available():
            _FK_BANK_CACHE.update(n=n, bank=None)
            return None
    except ImportError:
        _FK_BANK_CACHE.update(n=n, bank=None)
        return None

    const = _fk_screw_constants()
    dev = "cuda"
    q = np.random.default_rng(seed).uniform(const["lo"], const["hi"], size=(n, 7)).astype(np.float32)
    qt = torch.from_numpy(q).to(dev)
    axes = torch.from_numpy(const["axes"].astype(np.float32)).to(dev)
    points = torch.from_numpy(const["points"].astype(np.float32)).to(dev)
    p7_0 = torch.from_numpy(const["p7_0"].astype(np.float32)).to(dev)
    R7_0 = torch.from_numpy(const["R7_0"].astype(np.float32)).to(dev)
    R70 = torch.from_numpy(const["R70"].astype(np.float32)).to(dev)
    eye3 = torch.eye(3, device=dev)

    def rodrigues(axis, ang):  # axis(3,), ang(n,) → (n,3,3)
        K = torch.zeros(3, 3, device=dev)
        K[0, 1], K[0, 2] = -axis[2], axis[1]
        K[1, 0], K[1, 2] = axis[2], -axis[0]
        K[2, 0], K[2, 1] = -axis[1], axis[0]
        a = ang.view(-1, 1, 1)
        return eye3.unsqueeze(0) + torch.sin(a) * K + (1.0 - torch.cos(a)) * (K @ K)

    # 串联链组合: (R,p)·(Rj,pj) = (R·Rj, p + R·pj) — 先用旧 R 平移再更新 R
    R = eye3.unsqueeze(0).expand(n, 3, 3).clone()
    p = torch.zeros(n, 3, device=dev)
    for j in range(7):
        Rj = rodrigues(axes[j], qt[:, j])
        pj = torch.einsum("nij,j->ni", eye3 - Rj, points[j])  # (I-Rj)·o_j
        p = p + torch.einsum("nij,nj->ni", R, pj)
        R = R @ Rj
    R7 = R @ R7_0
    p7 = p + torch.einsum("nij,j->ni", R, p7_0)
    tcp = p7 + torch.einsum("nij,j->ni", R7, torch.as_tensor(link7_to_tcp(), dtype=qt.dtype, device=dev))
    hand = R7 @ R70

    bank = {"device": dev, "joints": qt, "tcp": tcp, "hand": hand, "n": n, "const": const}
    _validate_fk_bank(bank)
    _FK_BANK_CACHE.update(n=n, bank=bank)
    return bank


def _validate_fk_bank(bank, k_check=500):
    """抽样对比 GPU 批量 FK 与 MuJoCo FK, 超阈值抛错(防螺旋轴提取错误)."""
    import mujoco

    model, data = _o6_mj_model()
    jids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"openarm_right_joint{i+1}") for i in range(7)]
    l7 = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "openarm_right_link7")
    wid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "right_hand_rot70")
    picks = np.random.default_rng(123).integers(0, bank["n"], k_check)
    joints_cpu = bank["joints"][picks.tolist()].cpu().numpy()
    tcp_cpu = bank["tcp"][picks.tolist()].cpu().numpy()
    hand_cpu = bank["hand"][picks.tolist()].cpu().numpy()
    max_dp, max_da = 0.0, 0.0
    for i in range(k_check):
        for jid, v in zip(jids, joints_cpu[i]):
            data.qpos[model.jnt_qposadr[jid]] = float(v)
        mujoco.mj_forward(model, data)
        R7 = data.xmat[l7].reshape(3, 3)
        tcp_mj = data.xpos[l7] + R7 @ link7_to_tcp()
        hand_mj = data.xmat[wid].reshape(3, 3)
        max_dp = max(max_dp, float(np.linalg.norm(tcp_cpu[i] - tcp_mj)))
        cos_a = np.clip((np.trace(hand_cpu[i].T @ hand_mj) - 1.0) / 2.0, -1.0, 1.0)
        max_da = max(max_da, float(np.degrees(np.arccos(cos_a))))
    if max_dp > 1e-3 or max_da > 0.1:
        raise RuntimeError(f"GPU FK 校验失败: 最大位置误差 {max_dp*1000:.3f}mm, 姿态误差 {max_da:.4f}°")


def _fk_bank_nearest(bank, tcp_pos, R_ref, pos_tol_m, ang_tol_deg):
    """库中查找距 (tcp_pos, R_ref) 位置<pos_tol 且姿态角<ang_tol 的最近样本.

    返回该样本关节角 (7,) np 或 None(无近邻 → 该位姿按流形判不可达)."""
    import torch

    dev = bank["device"]
    d_pos = torch.norm(bank["tcp"] - torch.tensor(np.asarray(tcp_pos, dtype=np.float32), device=dev), dim=1)
    Rt = torch.tensor(np.asarray(R_ref, dtype=np.float32), device=dev)
    tr = torch.einsum("nij,ij->n", bank["hand"], Rt)  # trace(R_bankᵀ R_ref)
    ang = torch.rad2deg(torch.acos(torch.clamp((tr - 1.0) / 2.0, -1.0, 1.0)))
    mask = (d_pos < float(pos_tol_m)) & (ang < float(ang_tol_deg))
    if not bool(mask.any()):
        return None
    k = int(torch.argmin(torch.where(mask, ang, torch.full_like(ang, 1e9))))
    return bank["joints"][k].cpu().numpy()


# ---- 姿态投影: 把模型输出姿态替换为臂在该位置能实现的最近姿态 --------------
# 背景: OpenArm 在桌面工作区(x 0.3~0.5, z 0.2~0.4)缺乏朝下姿态自由度,
# 而模型(看桌上物体)始终要求手从上往下接近 → 20万FK采样显示 0% 候选可达.
# 方案: 采样 20 万随机关节角 FK, 在物体位置附近找到臂能实现的 TCP 姿态,
# 用最近可达姿态替换模型的原始姿态(保持抓取位置不变).
_FK_SAMPLES_CACHE: dict = {}


def _build_fk_samples(n=50000, seed=0):
    """随机采样臂全工作空间的 TCP 位置与【手部坐标系】姿态.

    姿态记录 right_hand_rot70 wrapper 的世界姿态(= R_link7 @ R70),
    与 VLG 抓取姿态(手部系)同坐标系 — 直接可比, 无系统性 wrapper 偏差.
    位置仍为 URDF TCP(link7 + z·0.2025, 含 22.5mm 安装偏移), 与 IK 目标口径一致."""
    import mujoco
    if _FK_SAMPLES_CACHE.get("n") == n:
        return _FK_SAMPLES_CACHE
    model, data = _o6_mj_model()
    rng = np.random.default_rng(seed)
    jids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"openarm_right_joint{i+1}") for i in range(7)]
    lo = np.array([model.jnt_range[j][0] for j in jids])
    hi = np.array([model.jnt_range[j][1] for j in jids])
    l7 = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "openarm_right_link7")
    wid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "right_hand_rot70")
    positions = np.zeros((n, 3))
    rotations = np.zeros((n, 3, 3))
    joints = np.zeros((n, 7))
    for k in range(n):
        q = rng.uniform(lo, hi)
        for jid, v in zip(jids, q):
            data.qpos[model.jnt_qposadr[jid]] = v
        mujoco.mj_forward(model, data)
        R7 = data.xmat[l7].reshape(3, 3)
        positions[k] = data.xpos[l7] + R7 @ link7_to_tcp()
        rotations[k] = data.xmat[wid].reshape(3, 3)  # 手部系姿态 = R7 @ R70
        joints[k] = q
    _FK_SAMPLES_CACHE.clear()
    _FK_SAMPLES_CACHE.update(n=n, positions=positions, rotations=rotations, joints=joints)
    return _FK_SAMPLES_CACHE


def _project_orientation(target_pos, target_R, radius_m=0.05,
                         closing_axis_local=None, max_closing_elevation_deg=None,
                         max_ap_z=0.0):
    """把模型姿态(手部坐标系)投影到臂在该位置能实现的手部系最近姿态.

    在 target_pos 附近 radius_m 范围内找到 FK 样本(姿态为手部系), 按四元数
    角度取最近的姿态作为替代. 返回 (投影后 R[手部系], 偏差角度°, 是否有意义,
    样本关节角) — 关节角可作 IK 种子(样本本身即可解见证, 避免大偏差姿态
    落在 home 种子的收敛盆外).

    闭合轴约束(推荐开启): closing_axis_local 为该抓型的物理对握轴(手部系,
    见 _O6_OPPOSITION_AXES)时, 只在"对握轴仰角 ≤ max_closing_elevation_deg"
    的样本中选最近姿态 — 防止投影选出一指在上/一指在下的近垂直闭合退化姿态.
    无满足约束的样本时回退无约束选择(由调用方经仰角复核获知).

    GPU 路径: _fk_bank 可用时全批量计算(~ms); 否则回退下方 CPU 逐样本路径."""
    if max_closing_elevation_deg is None:
        max_closing_elevation_deg = _O6_CLOSING_ELEVATION_LIMIT_DEG
    bank = _fk_bank()
    if bank is not None:
        import torch

        dev = bank["device"]
        d_pos = torch.norm(bank["tcp"] - torch.tensor(
            np.asarray(target_pos, dtype=np.float32), device=dev), dim=1)
        pool = (d_pos < float(radius_m)).nonzero(as_tuple=True)[0]
        if int(pool.numel()) < 1:
            return target_R, 180.0, False, None
        if closing_axis_local is not None:
            hands_pool = bank["hand"][pool]
            _v = torch.tensor(np.asarray(closing_axis_local, dtype=np.float32), device=dev)
            _elev = torch.rad2deg(torch.arcsin(torch.clamp((hands_pool @ _v)[:, 2].abs(), 0.0, 1.0)))
            _apz = hands_pool[:, 2, 0]
            _joint = (_elev <= float(max_closing_elevation_deg)) & (_apz <= float(max_ap_z))
            if bool(_joint.any()):
                sel = pool[_joint]
            else:
                _closing_only = _elev <= float(max_closing_elevation_deg)
                sel = pool[_closing_only] if bool(_closing_only.any()) else pool
        else:
            sel = pool
        Rt = torch.tensor(np.asarray(target_R, dtype=np.float32), device=dev)
        tr = torch.einsum("nij,ij->n", bank["hand"][sel], Rt)
        ang = torch.rad2deg(torch.acos(torch.clamp((tr - 1.0) / 2.0, -1.0, 1.0)))
        j = int(torch.argmin(ang))
        k = int(sel[j])
        return (bank["hand"][k].cpu().numpy().astype(np.float64),
                float(ang[j]), True, bank["joints"][k].cpu().numpy().astype(np.float64))
    # ---- CPU 回退路径 ----
    import mujoco
    fk = _build_fk_samples()
    # 位置过滤
    near = np.linalg.norm(fk["positions"] - target_pos, axis=1) < radius_m
    if near.sum() < 1:
        return target_R, 180.0, False, None
    pool = np.flatnonzero(near)
    if closing_axis_local is not None:
        _v = np.asarray(closing_axis_local, dtype=np.float64)
        _w = fk["rotations"][pool] @ _v  # (n,3) 对握轴世界向量
        _elev = np.degrees(np.arcsin(np.clip(np.abs(_w[:, 2]), 0.0, 1.0)))
        _apz = fk["rotations"][pool][:, 2, 0]
        # 联合约束: 闭合仰角 ≤ 阈值 且 接近轴不朝上(ap_z≤max_ap_z, 防指尖朝上怪姿);
        # 无联合满足者逐级放宽: 仅闭合约束 → 无约束
        _joint = pool[(_elev <= float(max_closing_elevation_deg)) & (_apz <= float(max_ap_z))]
        if len(_joint) > 0:
            pool = _joint
        else:
            _closing_only = pool[_elev <= float(max_closing_elevation_deg)]
            if len(_closing_only) > 0:
                pool = _closing_only
    # 模型姿态四元数
    q_target = np.zeros(4)
    mujoco.mju_mat2Quat(q_target, target_R.reshape(-1))
    # 找最近的可达姿态
    best_da = 999.0
    best_R = target_R
    best_q = None
    for k in pool:
        R_k = fk["rotations"][k]
        q_k = np.zeros(4)
        mujoco.mju_mat2Quat(q_k, R_k.reshape(-1))
        da = np.degrees(2 * np.arccos(np.clip(abs(q_k @ q_target), 0, 1)))
        if da < best_da:
            best_da = da
            best_R = R_k.copy()
            best_q = fk["joints"][k].copy() if fk.get("joints") is not None else None
    return best_R, best_da, True, best_q


def _project_and_solve_constrained(node,args,grasp_pos_cc,orig_R,grasp_type,cc_offset,radius_m=.10,max_tries=8,use_constraint=True,width_m=None):
    from o6_mapping.projection import eligibility,closing_axes
    from o6_mapping.se3_calibration import lookup_grasp_se3
    if not use_constraint:raise ValueError('unconstrained projection is diagnostic-only')
    if width_m is None:raise ValueError('projection requires actual candidate width')
    limit=float(getattr(args,'max_projection_deg',20.))
    if not 0<=limit<=20:raise ValueError('formal projection must be within 20 degrees')
    cal=lookup_grasp_se3(width_m,grasp_type)
    bank=_fk_bank()
    if bank is not None:
        positions=bank['tcp'].cpu().numpy()
        hands=bank['hand'].cpu().numpy()
        joints=bank['joints'].cpu().numpy()
    else:
        fk=_build_fk_samples();positions=fk['positions'];hands=fk['rotations'];joints=fk['joints']
    rotations=hands@_o6_wrapper_rotation().T
    mask,metrics=eligibility(positions,rotations,grasp_pos_cc,_hand_to_link7_rotation(orig_R),
        cc_offset,cal['tcp_to_grasp_rotation'],closing_axes(float(width_m),int(grasp_type)),radius=radius_m,max_deg=limit)
    indices=np.flatnonzero(mask)
    indices=indices[np.argsort(metrics['deviation_deg'][indices],kind='stable')][:max_tries]
    for k in indices:
        tcp=np.asarray(grasp_pos_cc)-rotations[k]@cc_offset
        quat=quaternion_xyzw_from_wxyz(_quat_wxyz_from_matrix(rotations[k]))
        req=_build_ik_request(node,args,tcp,quat)
        q=_solve_ik_once(node,args,req,RIGHT_ARM_JOINTS,list(map(float,joints[k])),timeout_s=.5)
        if q is not None:
            return {'q':q,'R_hand':hands[k],'deviation_deg':float(metrics['deviation_deg'][k]),
                    'closing_elev_deg':float(metrics['closing_elevations_deg'][k].max()),
                    'closing_elevations_deg':metrics['closing_elevations_deg'][k].tolist(),'ap_z':float(metrics['approach_z'][k])}
    return None



def _o6_mj_model():
    """加载并缓存修复版 O6 MuJoCo 模型(镜像+70°)."""
    if _O6_MJ_CACHE.get("model") is None:
        import mujoco
        _O6_MJ_CACHE["model"] = __import__('o6_mapping.hand_geometry', fromlist=['load_mujoco_model']).load_mujoco_model(str(_O6_MJCF_PATH))
        _O6_MJ_CACHE["data"] = mujoco.MjData(_O6_MJ_CACHE["model"])
    return _O6_MJ_CACHE["model"], _O6_MJ_CACHE["data"]


def _o6_attached_collision_object(preshape_angles):
    """O6 手 attached mesh 碰撞体: MuJoCo FK(预闭合手姿) + 12 节凸包, 挂 openarm_right_link7."""
    import mujoco
    from geometry_msgs.msg import Point, Pose
    from moveit_msgs.msg import AttachedCollisionObject, CollisionObject
    from shape_msgs.msg import Mesh, MeshTriangle

    model, data = _o6_mj_model()
    # Candidate geometry must not inherit arm/hand state from a previous FK.
    mujoco.mj_resetData(model, data)

    for name, angle in preshape_angles.items():
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if jid >= 0:
            lo, hi = model.jnt_range[jid]
            data.qpos[model.jnt_qposadr[jid]] = float(np.clip(angle, lo, hi))
    mujoco.mj_forward(model, data)

    link7 = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "openarm_right_link7")
    p7 = data.xpos[link7].copy()
    r7t = data.xmat[link7].reshape(3, 3).T.copy()

    obj = CollisionObject()
    obj.header.frame_id = "openarm_right_link7"
    obj.id = "o6_hand_collision"
    obj.operation = CollisionObject.ADD

    for body_name, mesh_name in _O6_MESH_GEOMS:
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body_name)
        if bid < 0:
            raise RuntimeError(f"O6 body missing: {body_name}")
        geom_id = None
        for g in range(model.body_geomadr[bid], model.body_geomadr[bid] + model.body_geomnum[bid]):
            if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and \
                    mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_MESH, model.geom_dataid[g]) == mesh_name:
                geom_id = g
                break
        if geom_id is None:
            raise RuntimeError(f"O6 geom for mesh {mesh_name} not found on {body_name}")

        pos = r7t @ (data.geom_xpos[geom_id] - p7)
        rot_rel = r7t @ data.geom_xmat[geom_id].reshape(3, 3)
        quat_wxyz = np.zeros(4)
        mujoco.mju_mat2Quat(quat_wxyz, rot_rel.reshape(-1))

        from o6_mapping.hand_geometry import mujoco_mesh
        verts, faces = mujoco_mesh(model, mesh_name)
        mesh = Mesh()
        mesh.vertices = [Point(x=float(v[0]), y=float(v[1]), z=float(v[2])) for v in verts]
        mesh.triangles = [MeshTriangle(vertex_indices=[int(f[0]), int(f[1]), int(f[2])]) for f in faces]
        obj.meshes.append(mesh)
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = float(pos[0]), float(pos[1]), float(pos[2])
        pose.orientation.x, pose.orientation.y = float(quat_wxyz[1]), float(quat_wxyz[2])
        pose.orientation.z, pose.orientation.w = float(quat_wxyz[3]), float(quat_wxyz[0])
        obj.mesh_poses.append(pose)

    attached = AttachedCollisionObject()
    attached.link_name = "openarm_right_link7"
    attached.object = obj
    attached.touch_links = [
        "openarm_right_link7",
        "openarm_right_hand",
        "openarm_right_hand_tcp",
        "openarm_right_left_finger",
        "openarm_right_right_finger",
    ]
    return attached


def _apply_attached_collision_object(node, attached, args):
    """attached object 必须进入 robot_state(非 world), 单独走 apply_planning_scene."""
    from moveit_msgs.msg import PlanningScene
    from moveit_msgs.srv import ApplyPlanningScene

    scene = PlanningScene()
    scene.is_diff = True
    scene.robot_state.is_diff = True
    scene.robot_state.attached_collision_objects = [attached]

    client = node.create_client(ApplyPlanningScene, args.apply_planning_scene)
    if not client.wait_for_service(timeout_sec=float(args.service_timeout_s)):
        raise TimeoutError(f"service unavailable: {args.apply_planning_scene}")
    req = ApplyPlanningScene.Request()
    req.scene = scene
    future = client.call_async(req)
    import rclpy

    rclpy.spin_until_future_complete(node, future, timeout_sec=float(args.service_timeout_s))
    node.destroy_client(client)
    if not future.done() or future.result() is None:
        raise TimeoutError(f"timed out applying attached object via {args.apply_planning_scene}")
    if not future.result().success:
        raise RuntimeError(f"{args.apply_planning_scene} returned success=false for attached object")
    return True


def _allow_hand_object_contact(node, object_ids, args, allowed=True):
    """ACM 豁免/恢复: 手部碰撞体 × 目标抓取物 允许接触(夹持=受控接触).

    实现要点 — 必须全量 merge, 不能发最小 2×2 diff:
    MoveIt 对 ApplyPlanningScene 中非空 ACM 是整体替换语义(acm_ = msg),
    最小矩阵会抹掉 SRDF 相邻连杆豁免(实测 start check 立即报 link1<->link2
    碰撞)。因此先 GET 当前完整 ACM(含 SRDF 豁免), 仅翻转 手×每个目标物
    的格子, 再整体 apply。allowed=False 用于规划结束后恢复原状。
    """
    import rclpy
    from moveit_msgs.msg import AllowedCollisionEntry, AllowedCollisionMatrix, PlanningScene
    from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene

    gclient = node.create_client(GetPlanningScene, args.get_planning_scene)
    if not gclient.wait_for_service(timeout_sec=float(args.service_timeout_s)):
        raise TimeoutError("get_planning_scene unavailable")
    greq = GetPlanningScene.Request()
    greq.components.components = greq.components.ALLOWED_COLLISION_MATRIX
    gfuture = gclient.call_async(greq)
    rclpy.spin_until_future_complete(node, gfuture, timeout_sec=float(args.service_timeout_s))
    node.destroy_client(gclient)
    if not gfuture.done() or gfuture.result() is None:
        raise TimeoutError("get_planning_scene timed out")
    old_acm = gfuture.result().scene.allowed_collision_matrix
    old_names = list(old_acm.entry_names)
    old_vals = {}
    for i, n1 in enumerate(old_names):
        row = list(old_acm.entry_values[i].enabled)
        for j, n2 in enumerate(old_names):
            old_vals[(n1, n2)] = bool(row[j])

    hand_id = "o6_hand_collision"
    names = list(old_names)
    for n in [hand_id] + list(object_ids):
        if n not in names:
            names.append(n)
    matrix = AllowedCollisionMatrix()
    matrix.entry_names = names
    for n1 in names:
        entry = AllowedCollisionEntry()
        row = []
        for n2 in names:
            v = old_vals.get((n1, n2))
            if v is None:
                v = True if n1 == n2 else False
            row.append(bool(v))
        entry.enabled = row
        matrix.entry_values.append(entry)
    for obj_id in object_ids:
        ia, ib = names.index(hand_id), names.index(obj_id)
        matrix.entry_values[ia].enabled[ib] = bool(allowed)
        matrix.entry_values[ib].enabled[ia] = bool(allowed)

    scene = PlanningScene()
    scene.is_diff = True
    scene.allowed_collision_matrix = matrix
    aclient = node.create_client(ApplyPlanningScene, args.apply_planning_scene)
    if not aclient.wait_for_service(timeout_sec=float(args.service_timeout_s)):
        raise TimeoutError(f"service unavailable: {args.apply_planning_scene}")
    areq = ApplyPlanningScene.Request()
    areq.scene = scene
    afuture = aclient.call_async(areq)
    rclpy.spin_until_future_complete(node, afuture, timeout_sec=float(args.service_timeout_s))
    node.destroy_client(aclient)
    if not afuture.done() or afuture.result() is None or not afuture.result().success:
        raise RuntimeError(f"ACM merge apply failed (allowed={allowed})")
    return True


def _approach_segment_mask(joint_rows, grasp_position, radius_m):
    """按 TCP 位置距抓取点距离划分轨迹点: True=贴合段(<=radius), False=路径段。

    GPU 分段轨迹检查的分界: 路径段(球外)严格检查含目标簇在内的全部障碍,
    防 ACM 豁免后'手横穿物体'的路径被无感放行; 贴合段(球内)豁免目标簇。
    """
    import mujoco
    model, data = _o6_mj_model()
    jids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT,
                              f"openarm_right_joint{i + 1}") for i in range(7)]
    adrs = [model.jnt_qposadr[j] for j in jids]
    bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "openarm_right_link7")
    offset = link7_to_tcp()
    target = np.asarray(grasp_position, dtype=np.float64)
    mask = []
    for row in joint_rows:
        for addr, value in zip(adrs, row):
            data.qpos[addr] = float(value)
        mujoco.mj_forward(model, data)
        rotation = data.xmat[bid].reshape(3, 3)
        tcp = data.xpos[bid] + rotation @ offset
        mask.append(bool(np.linalg.norm(tcp - target) <= float(radius_m)))
    return mask


def _gpu_feedback_spheres(path_results, grasp_position, keepout_m, radius_m,
                          base_frame, attempt, voxel_m=0.05, max_spheres=40):
    """把 GPU 路径段碰点转成临时球体 CollisionObject, 供下一轮 OMPL 绕行.

    - 碰点取各碰撞路点的 nearest_contacts[*].obstacle_point_world(障碍表面点);
    - 距抓取点 <= keepout_m 的点跳过(贴合段领地, 防止堵死终点);
    - voxel 去重 + 上限, 防止对象爆炸;
    - 球体走 planning_scene_diff, 不持久污染场景。
    """
    from geometry_msgs.msg import Point, Pose
    from moveit_msgs.msg import CollisionObject
    from shape_msgs.msg import SolidPrimitive

    grasp = np.asarray(grasp_position, dtype=np.float64)
    seen = set()
    objects = []
    for result in path_results or []:
        if result.get("collision_free"):
            continue
        for contact in (result.get("nearest_contacts") or {}).values():
            raw = contact.get("obstacle_point_world")
            if raw is None:
                continue
            p = np.asarray(raw, dtype=np.float64).reshape(3)
            if float(np.linalg.norm(p - grasp)) <= float(keepout_m):
                continue
            key = tuple(np.floor(p / float(voxel_m)).astype(np.int64))
            if key in seen:
                continue
            seen.add(key)
            obj = CollisionObject()
            obj.id = f"gpu_feedback_{attempt}_{len(objects)}"
            obj.header.frame_id = str(base_frame)
            primitive = SolidPrimitive()
            primitive.type = SolidPrimitive.SPHERE
            primitive.dimensions = [float(radius_m)]
            obj.primitives = [primitive]
            pose = Pose()
            pose.position = Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))
            pose.orientation.w = 1.0
            obj.primitive_poses = [pose]
            obj.operation = CollisionObject.ADD
            objects.append(obj)
            if len(objects) >= int(max_spheres):
                return objects
    return objects


def _build_ik_request(node, args, target_position, target_quat):
    """构造 /compute_ik 请求(world TCP 位姿 → link0 系 link7 位姿).

    KDL IK 服务不接受 world 系目标(实测恒 -31), 必须用 group 基座系
    (openarm_right_link0) 表达 → 经 TF 把 world 目标变换过去.
    同时不设 ik_link_name(KDL chain 末端=link7): 目标 TCP 位姿换算到
    link7 = 位置沿 TCP z 轴回退 0.2025m, 姿态不变(link7→tcp 纯平移, 含 22.5mm 安装偏移, TF 实证).
    avoid_collisions=False: 纯运动学反解(精确抓取位形手部与目标物必然相交,
    True 可能拒绝接触位姿); 碰撞安全须由后续完整规划和轨迹检查验证."""
    import mujoco as _mj
    from geometry_msgs.msg import PoseStamped
    from moveit_msgs.srv import GetPositionIK

    req = GetPositionIK.Request()
    req.ik_request.group_name = args.group_name
    _Rt = np.zeros(9)
    _mj.mju_quat2Mat(_Rt, np.array([float(target_quat[3]), float(target_quat[0]),
                                    float(target_quat[1]), float(target_quat[2])]))
    _Rt = _Rt.reshape(3, 3)
    _link7_pos_world = np.asarray(target_position, dtype=np.float64) - _Rt @ link7_to_tcp()

    _IK_BASE = "openarm_right_link0"
    p0, q0 = _lookup_current_pose(node, args.base_frame, _IK_BASE, args.tf_timeout_s)
    _R0 = np.zeros(9)
    _mj.mju_quat2Mat(_R0, np.array([float(q0[3]), float(q0[0]), float(q0[1]), float(q0[2])]))
    _R0 = _R0.reshape(3, 3)
    pos_base = _R0.T @ (_link7_pos_world - p0)
    R_base = _R0.T @ _Rt
    q_base = np.zeros(4)
    _mj.mju_mat2Quat(q_base, R_base.reshape(-1))

    pose = PoseStamped()
    pose.header.frame_id = _IK_BASE
    pose.header.stamp = node.get_clock().now().to_msg()
    pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = (
        float(pos_base[0]), float(pos_base[1]), float(pos_base[2]))
    pose.pose.orientation.x, pose.pose.orientation.y = float(q_base[1]), float(q_base[2])
    pose.pose.orientation.z, pose.pose.orientation.w = float(q_base[3]), float(q_base[0])
    req.ik_request.pose_stamped = pose
    req.ik_request.avoid_collisions = False
    req.ik_request.timeout.sec = 2
    req.ik_request.timeout.nanosec = 0
    return req


def _solve_ik_once(node, args, req, seed_names, q_seed, timeout_s=None):
    """单次 /compute_ik 调用(单种子, 不重试). 返回 7 关节列表或 None.

    timeout_s: 覆盖 KDL 超时(筛查用 0.5s — 收敛案例 <0.3s, 无解案例快速失败)."""
    from moveit_msgs.srv import GetPositionIK
    from client.ik_transport import call_ik_service

    req.ik_request.robot_state.joint_state.name = list(seed_names)
    req.ik_request.robot_state.joint_state.position = [float(v) for v in q_seed]
    if timeout_s is not None:
        req.ik_request.timeout.sec = int(float(timeout_s))
        req.ik_request.timeout.nanosec = int((float(timeout_s) % 1.0) * 1e9)
    # Keep DDS endpoints for this node; node.destroy_node() owns their cleanup.
    client = getattr(node, '_vlg_ik_client', None)
    if client is None:
        client = node.create_client(GetPositionIK, args.compute_ik)
        node._vlg_ik_client = client
    resp = call_ik_service(node,client,req,
        service_timeout_s=float(args.service_timeout_s),
        response_timeout_s=float(args.service_timeout_s)+4.,
        queue_timeout_s=float(getattr(args,'ik_queue_timeout_s',60.)))
    if int(resp.error_code.val) == 1:
        _solve_ik_once.last_error = 0
        solution = {n: float(v) for n, v in zip(resp.solution.joint_state.name,
                                                resp.solution.joint_state.position)}
        if any(j not in solution for j in RIGHT_ARM_JOINTS):
            raise RuntimeError('IK response has incomplete right-arm joints')
        return [solution[j] for j in RIGHT_ARM_JOINTS]
    if int(resp.error_code.val) not in (-31,-6):
        raise RuntimeError(f'IK service error: {resp.error_code.val}')
    _solve_ik_once.last_error = int(resp.error_code.val)
    return None


_solve_ik_once.last_error = 0


def _solve_hand_pose_fast(node, args, grasp_pos_cc, R_hand, cc_offset,
                          pos_tol_m=0.03, ang_tol_deg=12.0):
    """Use FK samples as IK seeds; a finite sample bank cannot prove failure."""
    import mujoco

    R7 = _hand_to_link7_rotation(R_hand)
    _d = np.asarray(cc_offset, dtype=np.float64) if cc_offset is not None else np.zeros(3)
    tcp = np.asarray(grasp_pos_cc, dtype=np.float64) - R7 @ _d
    q_w = np.zeros(4)
    mujoco.mju_mat2Quat(q_w, R7.reshape(-1))
    quat = [float(q_w[1]), float(q_w[2]), float(q_w[3]), float(q_w[0])]
    bank = _fk_bank()
    if bank is not None:
        witness = _fk_bank_nearest(bank, tcp, R_hand, pos_tol_m, ang_tol_deg)
        seed_values = witness if witness is not None else [0.0,0.5,0.0,1.0,0.0,0.3,0.0]
        seed = dict(zip(RIGHT_ARM_JOINTS, [float(v) for v in seed_values]))
        req = _build_ik_request(node, args, tcp.tolist(), quat)
        return _solve_ik_once(node, args, req, seed.keys(), list(seed.values()))
    home = dict(zip(RIGHT_ARM_JOINTS, [0.0, 0.5, 0.0, 1.0, 0.0, 0.3, 0.0]))
    return _solve_ik_precise(node, args, tcp.tolist(), quat, home)


def _solve_ik_precise(node, args, target_position, target_quat, seed_state):
    """GetPositionIK(/compute_ik) 精确反解抓取位姿(4 种子重试).

    KDL 数值 IK 有局部收敛失败(-31 NO_IK_SOLUTION), 用多个扰动种子重试:
    传入种子 → home → 两次高斯扰动. 返回 7 关节角列表或 None."""
    req = _build_ik_request(node, args, target_position, target_quat)
    rng = np.random.default_rng(7)
    base_q = [float(v) for v in seed_state.values()]
    for attempt in range(4):
        if attempt == 0:
            q_seed = base_q  # 传入种子(OMPL 终态/投影样本)
        elif attempt == 1:
            # 回退到安全 home 种子: 预筛 IK 从 home 出发能收敛(判可达),
            # 但 OMPL 终态可能在 KDL 不同收敛盆 → 换种子重试
            q_seed = [0.0, 0.5, 0.0, 1.0, 0.0, 0.3, 0.0]
        else:
            q_seed = [q + float(rng.normal(0.0, 0.10)) for q in base_q]
        result = _solve_ik_once(node, args, req, seed_state.keys(), q_seed)
        if result is not None:
            return result
        _solve_ik_precise.last_error = _solve_ik_once.last_error
    return None


def _make_box_object(frame_id, object_id, position, quat_xyzw, dimensions):
    from moveit_msgs.msg import CollisionObject
    from shape_msgs.msg import SolidPrimitive

    primitive = SolidPrimitive()
    primitive.type = SolidPrimitive.BOX
    primitive.dimensions = [float(value) for value in dimensions]

    obj = CollisionObject()
    obj.header.frame_id = frame_id
    obj.id = object_id
    obj.primitives = [primitive]
    obj.primitive_poses = [_pose_msg(position, quat_xyzw)]
    obj.operation = CollisionObject.ADD
    return obj


def _make_mesh_object(frame_id, object_id, mesh_payload):
    from geometry_msgs.msg import Point
    from moveit_msgs.msg import CollisionObject
    from shape_msgs.msg import Mesh, MeshTriangle

    vertices = np.asarray(mesh_payload["vertices"], dtype=np.float64)
    triangles = np.asarray(mesh_payload["triangles"], dtype=np.int64)
    if vertices.ndim != 2 or vertices.shape[1] != 3 or len(vertices) < 4:
        raise ValueError(f"{object_id}: mesh vertices must be Nx3 with at least 4 points")
    if triangles.ndim != 2 or triangles.shape[1] != 3 or len(triangles) < 4:
        raise ValueError(f"{object_id}: mesh triangles must be Nx3 with at least 4 faces")

    mesh = Mesh()
    mesh.vertices = [Point(x=float(point[0]), y=float(point[1]), z=float(point[2])) for point in vertices]
    mesh.triangles = [
        MeshTriangle(vertex_indices=[int(face[0]), int(face[1]), int(face[2])])
        for face in triangles
    ]

    obj = CollisionObject()
    obj.header.frame_id = frame_id
    obj.id = object_id
    obj.meshes = [mesh]
    obj.mesh_poses = [_pose_msg(mesh_payload["position"], mesh_payload["quat_xyzw"])]
    obj.operation = CollisionObject.ADD
    return obj


def _make_obstacle_object(frame_id, box):
    mesh_payload = box.get("mesh")
    if box.get("geometry_type") == "mesh" and mesh_payload is not None:
        return _make_mesh_object(frame_id, box["id"], mesh_payload)
    return _make_box_object(
        frame_id,
        box["id"],
        box["position"],
        box["quat_xyzw"],
        box["dimensions"],
    )


def _make_remove_object(frame_id, object_id):
    from moveit_msgs.msg import CollisionObject

    obj = CollisionObject()
    obj.header.frame_id = frame_id
    obj.id = object_id
    obj.operation = CollisionObject.REMOVE
    return obj


def _make_detach_attached_object(object_id, link_name="openarm_right_link7"):
    """构造 attached collision object 的移除指令(清除遗留的手部凸包)."""
    from moveit_msgs.msg import AttachedCollisionObject, CollisionObject

    att = AttachedCollisionObject()
    att.link_name = link_name
    att.object.id = object_id
    att.object.operation = CollisionObject.REMOVE
    return att


def _apply_planning_scene(node, collision_objects, service_name, timeout_s, attached_removals=None, link_padding=None):
    from moveit_msgs.msg import PlanningScene
    from moveit_msgs.srv import ApplyPlanningScene

    client = node.create_client(ApplyPlanningScene, service_name)
    if not client.wait_for_service(timeout_sec=float(timeout_s)):
        raise TimeoutError(f"service unavailable: {service_name}")
    scene = PlanningScene()
    scene.is_diff = True
    scene.world.collision_objects = list(collision_objects)
    # robot_state 显式声明为 diff — 默认 is_diff=False 会被监视器当作"全量替换",
    # 可能误清/误动 attached 状态
    scene.robot_state.is_diff = True
    if attached_removals:
        scene.robot_state.attached_collision_objects = list(attached_removals)
    if link_padding is not None:
        scene.link_padding = list(link_padding)
    req = ApplyPlanningScene.Request()
    req.scene = scene
    future = client.call_async(req)
    import rclpy

    rclpy.spin_until_future_complete(node, future, timeout_sec=float(timeout_s))
    node.destroy_client(client)
    if not future.done() or future.result() is None:
        raise TimeoutError(f"timed out applying planning scene via {service_name}")
    if not future.result().success:
        raise RuntimeError(f"{service_name} returned success=false")
    return True


def _publish_planning_scene_topics(node, collision_objects, collision_topic, planning_scene_topic, duration_s=1.0, attached_removals=None, link_padding=None):
    from moveit_msgs.msg import CollisionObject, PlanningScene

    collision_pub = node.create_publisher(CollisionObject, collision_topic, 10)
    scene_pub = node.create_publisher(PlanningScene, planning_scene_topic, 10)
    deadline = time.monotonic() + float(duration_s)
    import rclpy

    while rclpy.ok() and time.monotonic() < deadline:
        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = list(collision_objects)
        scene.robot_state.is_diff = True
        if attached_removals:
            scene.robot_state.attached_collision_objects = list(attached_removals)
        if link_padding is not None:
            scene.link_padding = list(link_padding)
        scene_pub.publish(scene)
        for obj in collision_objects:
            collision_pub.publish(obj)
        rclpy.spin_once(node, timeout_sec=0.02)
        time.sleep(0.05)
    collision_subscribers = collision_pub.get_subscription_count()
    scene_subscribers = scene_pub.get_subscription_count()
    node.destroy_publisher(collision_pub)
    node.destroy_publisher(scene_pub)
    if collision_subscribers <= 0 and scene_subscribers <= 0:
        raise RuntimeError(
            f"no subscribers on {collision_topic} or {planning_scene_topic}; cannot publish planning scene"
        )
    return {
        "transport": "topic",
        "collision_topic": collision_topic,
        "planning_scene_topic": planning_scene_topic,
        "collision_subscribers": int(collision_subscribers),
        "planning_scene_subscribers": int(scene_subscribers),
    }


def _apply_planning_scene_with_fallback(node, collision_objects, args, attached_removals=None, link_padding=None):
    if args.scene_transport == "none":
        return {"transport": "none"}
    if args.scene_transport in ("auto", "service"):
        try:
            _apply_planning_scene(node, collision_objects, args.apply_planning_scene,
                                  args.service_timeout_s, attached_removals=attached_removals,
                                  link_padding=link_padding)
            return {"transport": "service", "service": args.apply_planning_scene}
        except Exception as exc:
            if args.scene_transport == "service":
                raise
            service_error = str(exc)
    else:
        service_error = None
    topic_report = _publish_planning_scene_topics(
        node,
        collision_objects,
        args.collision_object_topic,
        args.planning_scene_topic,
        duration_s=args.scene_publish_s,
        attached_removals=attached_removals,
        link_padding=link_padding,
    )
    if service_error:
        topic_report["service_error"] = service_error
        topic_report["transport"] = "topic_fallback"
    return topic_report


def _lookup_current_pose(node, base_frame, link_name, timeout_s):
    import rclpy
    from tf2_ros import Buffer, TransformException, TransformListener

    buffer = Buffer()
    listener = TransformListener(buffer, node)
    deadline = time.monotonic() + float(timeout_s)
    last_error = None
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            try:
                tf = buffer.lookup_transform(base_frame, link_name, rclpy.time.Time())
                pos = np.array([tf.transform.translation.x, tf.transform.translation.y,
                                tf.transform.translation.z], dtype=np.float64)
                quat = np.array([tf.transform.rotation.x, tf.transform.rotation.y,
                                 tf.transform.rotation.z, tf.transform.rotation.w], dtype=np.float64)
                norm = np.linalg.norm(quat)
                quat = quat / norm if norm > 0 else np.array([0.,0.,0.,1.])
                return pos, quat
            except TransformException as exc:
                last_error = exc
                rclpy.spin_once(node, timeout_sec=0.05)
        raise TimeoutError(f"TF lookup failed {base_frame} <- {link_name}: {last_error}")
    finally:
        # del does not remove the node-owned subscriptions/callback references.
        # Repeated IK calls must not accumulate TF listeners on the same node.
        listener.unregister()


def _wait_joint_state(node, timeout_s):
    from sensor_msgs.msg import JointState

    result = {}

    def on_msg(msg):
        values = {}
        for index, name in enumerate(msg.name):
            if index < len(msg.position):
                values[name] = float(msg.position[index])
        if all(name in values for name in RIGHT_ARM_JOINTS):
            result.update({name: values[name] for name in RIGHT_ARM_JOINTS})

    sub = node.create_subscription(JointState, "/joint_states", on_msg, joint_state_subscription_qos())
    deadline = time.monotonic() + float(timeout_s)
    import rclpy

    while rclpy.ok() and time.monotonic() < deadline and not result:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_subscription(sub)
    if not result:
        raise TimeoutError("no complete right-arm /joint_states")
    return result


def _constraints_for_joints(joint_names, joint_values, tol=0.01):
    """构造关节空间目标约束(IK-first 方案: OMPL 到精确关节角而非位姿容差球)."""
    from moveit_msgs.msg import Constraints, JointConstraint

    constraints = Constraints()
    for name, value in zip(joint_names, joint_values):
        jc = JointConstraint()
        jc.joint_name = name
        jc.position = float(value)
        jc.tolerance_above = float(tol)
        jc.tolerance_below = float(tol)
        jc.weight = 1.0
        constraints.joint_constraints.append(jc)
    return constraints


def _constraints_for_pose(node, frame_id, link_name, target_position, target_quat, pos_tol, ori_tol):
    from moveit_msgs.msg import Constraints, OrientationConstraint, PositionConstraint
    from shape_msgs.msg import SolidPrimitive

    constraints = Constraints()
    stamp = node.get_clock().now().to_msg()

    sphere = SolidPrimitive()
    sphere.type = SolidPrimitive.SPHERE
    sphere.dimensions = [float(pos_tol)]

    pos = PositionConstraint()
    pos.header.frame_id = frame_id
    pos.header.stamp = stamp
    pos.link_name = link_name
    pos.constraint_region.primitives = [sphere]
    pos.constraint_region.primitive_poses = [_pose_msg(target_position, target_quat)]
    pos.weight = 1.0
    constraints.position_constraints = [pos]

    ori = OrientationConstraint()
    ori.header.frame_id = frame_id
    ori.header.stamp = stamp
    ori.link_name = link_name
    ori.orientation.x = float(target_quat[0])
    ori.orientation.y = float(target_quat[1])
    ori.orientation.z = float(target_quat[2])
    ori.orientation.w = float(target_quat[3])
    ori.absolute_x_axis_tolerance = float(ori_tol)
    ori.absolute_y_axis_tolerance = float(ori_tol)
    ori.absolute_z_axis_tolerance = float(ori_tol)
    ori.weight = 1.0
    constraints.orientation_constraints = [ori]
    return constraints


def _orientation_constraints_for_pose(node, frame_id, link_name, target_quat, ori_tol):
    from moveit_msgs.msg import Constraints, OrientationConstraint

    constraints = Constraints()
    stamp = node.get_clock().now().to_msg()

    ori = OrientationConstraint()
    ori.header.frame_id = frame_id
    ori.header.stamp = stamp
    ori.link_name = link_name
    ori.orientation.x = float(target_quat[0])
    ori.orientation.y = float(target_quat[1])
    ori.orientation.z = float(target_quat[2])
    ori.orientation.w = float(target_quat[3])
    ori.absolute_x_axis_tolerance = float(ori_tol)
    ori.absolute_y_axis_tolerance = float(ori_tol)
    ori.absolute_z_axis_tolerance = float(ori_tol)
    ori.weight = 1.0
    constraints.orientation_constraints = [ori]
    return constraints




# O6 手指主动关节(用于规划时设置预闭合手姿)
O6_FINGER_JOINTS = [
    "openarm_right_thumb_cmc_pitch",
    "openarm_right_index_mcp_pitch",
    "openarm_right_middle_mcp_pitch",
    "openarm_right_ring_mcp_pitch",
    "openarm_right_pinky_mcp_pitch",
]


def _o6_preshape_angles(grasp_width_m, grasp_type=None, extra_m=0.03):
    """从 O6 标定表读取预闭合手姿角度(宽度+3cm), 映射到 URDF 关节角.
    返回 {joint_name: angle} 或 None(表不可用时)."""
    try:
        from o6_mapping.mapping import joint_state_from_width

        return joint_state_from_width(
            float(grasp_width_m), grasp_type if grasp_type is not None else 1,
            extra_m=float(extra_m),
        )
    except Exception:
        return None


def _robot_state_from_positions(joint_positions, extra_joint_state=None):
    from moveit_msgs.msg import RobotState

    state = RobotState()
    names = list(RIGHT_ARM_JOINTS)
    values = [float(v) for v in np.asarray(joint_positions, dtype=np.float64).reshape(-1)]
    if extra_joint_state:
        for jname, jval in extra_joint_state.items():
            if jname not in names:
                names.append(jname)
                values.append(float(jval))
    state.joint_state.name = names
    state.joint_state.position = values
    state.is_diff = True
    return state


def _trajectory_payload(joint_trajectory, *, time_offset_s=0.0, time_step_s=None, reference_positions=None):
    points = list(joint_trajectory.points)
    if reference_positions is not None and points:
        first = np.asarray(points[0].positions, dtype=np.float64)
        reference = np.asarray(reference_positions, dtype=np.float64).reshape(-1)
        if first.shape == reference.shape and np.allclose(first, reference, rtol=1e-7, atol=1e-7):
            points = points[1:]
    payload = {
        "joint_names": list(joint_trajectory.joint_names),
        "points": [],
    }
    for index, point in enumerate(points):
        if time_step_s is None:
            time_from_start_s = float(point.time_from_start.sec) + float(point.time_from_start.nanosec) * 1e-9
            time_from_start_s += float(time_offset_s)
        else:
            time_from_start_s = float(time_offset_s) + float(index) * float(time_step_s)
        payload["points"].append(
            {
                "positions": list(point.positions),
                "velocities": list(point.velocities),
                "accelerations": list(point.accelerations),
                "time_from_start_s": time_from_start_s,
            }
        )
    return payload


def _trajectory_last_positions(trajectory):
    points = list((trajectory or {}).get("points") or [])
    if not points:
        raise ValueError("trajectory has no points")
    return np.asarray(points[-1]["positions"], dtype=np.float64)


def _trajectory_last_time_s(trajectory):
    points = list((trajectory or {}).get("points") or [])
    if not points:
        return 0.0
    return max(float(point.get("time_from_start_s", 0.0)) for point in points)


def _trajectory_points_retimed(points, *, start_time_s=0.0, reference_positions=None, default_step_s=0.1):
    points = list(points or [])
    if not points:
        return []

    raw_times = []
    for index, point in enumerate(points):
        raw_time = point.get("time_from_start_s", float(index) * float(default_step_s))
        try:
            raw_time = float(raw_time)
        except (TypeError, ValueError):
            raw_time = float(index) * float(default_step_s)
        raw_times.append(raw_time)

    finite_times = np.asarray([time for time in raw_times if np.isfinite(time)], dtype=np.float64)
    base_time = float(finite_times[0]) if finite_times.size else 0.0
    positive_deltas = np.diff(finite_times) if finite_times.size > 1 else np.asarray([], dtype=np.float64)
    positive_deltas = positive_deltas[np.isfinite(positive_deltas) & (positive_deltas > 1e-9)]
    step_s = float(np.median(positive_deltas)) if positive_deltas.size else float(default_step_s)
    if not np.isfinite(step_s) or step_s <= 0.0:
        step_s = float(default_step_s)

    normalized = []
    last_time = None
    for index, point in enumerate(points):
        raw_time = raw_times[index]
        if not np.isfinite(raw_time):
            raw_time = base_time + float(index) * step_s
        time_from_start_s = float(start_time_s) + (raw_time - base_time)
        if last_time is not None and time_from_start_s <= last_time:
            time_from_start_s = last_time + step_s
        new_point = dict(point)
        new_point["time_from_start_s"] = time_from_start_s
        normalized.append(new_point)
        last_time = time_from_start_s

    if reference_positions is not None and normalized:
        first_positions = np.asarray(normalized[0].get("positions", []), dtype=np.float64)
        reference_positions = np.asarray(reference_positions, dtype=np.float64).reshape(-1)
        if first_positions.shape == reference_positions.shape:
            # 段首与参考位形一致 → 丢弃重复点; 段首为同一位形的 IK 重解
            # (与前段末差 ~3e-3 rad, OMPL 终点容差 0.01 内) → 同样丢弃:
            # 保留会把首点重定时到 start_time_s, 与前段末点时间戳重复且
            # 关节值不同, 执行安全门"时间戳严格递增"校验直接拒绝。
            max_delta = float(np.max(np.abs(first_positions - reference_positions)))
            if max_delta <= 0.01:
                normalized = normalized[1:]

    return normalized


def _pregrasp_pose_from_rotation(grasp_position, grasp_rotation, offset_m, approach_dir=None):
    axis = np.asarray(grasp_rotation[:, 0], dtype=np.float64)
    if approach_dir is not None:
        candidate = np.asarray(approach_dir, dtype=np.float64).reshape(-1)
        if candidate.shape == (3,) and np.isfinite(candidate).all():
            candidate_norm = float(np.linalg.norm(candidate))
            if candidate_norm > 1e-9:
                axis = candidate / candidate_norm
    norm = float(np.linalg.norm(axis))
    if norm <= 1e-9:
        axis = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    else:
        axis = axis / norm
    position = np.asarray(grasp_position, dtype=np.float64) - axis * float(offset_m)
    quat = _quat_xyzw_from_matrix(grasp_rotation)
    return position, quat, axis


def _grasp_motion_targets(grasp_position, grasp_rotation, pregrasp_offset_m, final_approach_offset_m, approach_dir=None):
    pregrasp_position, pregrasp_quat, approach_axis = _pregrasp_pose_from_rotation(
        grasp_position,
        grasp_rotation,
        pregrasp_offset_m,
        approach_dir=approach_dir,
    )
    final_offset_m = min(float(final_approach_offset_m), float(pregrasp_offset_m) * 0.9)
    final_approach_position = np.asarray(grasp_position, dtype=np.float64) - approach_axis * final_offset_m
    final_approach_quat = quaternion_xyzw_from_wxyz(_quat_wxyz_from_matrix(grasp_rotation))
    return (
        pregrasp_position,
        pregrasp_quat,
        final_approach_position,
        final_approach_quat,
        approach_axis,
        final_offset_m,
    )


def _attach_candidate_to_state(state, args):
    """Explicit attachment prevents scene diffs from dropping the candidate hand."""
    state.is_diff = True
    attached = getattr(args, "_o6_attached", None)
    if attached is not None:
        state.attached_collision_objects = [attached]


def _candidate_scene_diff(goal, args):
    scene = goal.planning_options.planning_scene_diff
    scene.is_diff = True
    _attach_candidate_to_state(scene.robot_state, args)
    _attach_candidate_to_state(goal.request.start_state, args)


def _check_moveit_states(node, args, positions):
    """Validate against the same FCL scene/attached hand used by OMPL."""
    import rclpy
    from moveit_msgs.srv import GetStateValidity
    client = node.create_client(GetStateValidity, args.check_state_validity)
    try:
        if not client.wait_for_service(timeout_sec=float(args.service_timeout_s)):
            raise TimeoutError('state validity service unavailable')
        for index, q in enumerate(positions):
            request = GetStateValidity.Request()
            request.group_name = args.group_name
            request.robot_state = _robot_state_from_positions(q)
            _attach_candidate_to_state(request.robot_state, args)
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=float(args.service_timeout_s))
            if not future.done() or future.result() is None:
                raise TimeoutError('state validity response timed out')
            response = future.result()
            if not response.valid:
                return {'valid': False, 'checked': index+1, 'first_invalid_index': index,
                        'contacts': [{'body1': c.contact_body_1, 'body2': c.contact_body_2,
                                      'depth_m': float(c.depth)} for c in response.contacts]}
        return {'valid': True, 'checked': len(positions)}
    finally:
        node.destroy_client(client)


def _move_group_to_joints(node, args, target_joints, start_joint_state,
                          collision_objects=None, plan_only=True,
                          planning_phase="approach"):
    """Dispatch to one planner without sharing its solver implementation."""
    if args.planner == "ompl":
        return _ompl_plan_joints(node, args, target_joints, start_joint_state,
                                 collision_objects=collision_objects, plan_only=plan_only)
    if args.planner == "curobo":
        return _curobo_plan_joints(args, target_joints, start_joint_state,
                                   plan_only=plan_only, planning_phase=planning_phase)
    raise ValueError(f"Unsupported motion planner: {args.planner}")


def _curobo_plan_joints(args, target_joints, start_joint_state, *, plan_only, planning_phase):
    if not plan_only:
        raise RuntimeError("cuRobo direct MoveGroup execution is unsupported")
    from curobo_motion_planner import get_planner
    return get_planner(args).plan_joints(start_joint_state, target_joints, args,
                                         phase=planning_phase)


def _ompl_plan_joints(node, args, target_joints, start_joint_state,
                      collision_objects=None, plan_only=True):
    """OMPL MoveGroup request and response, independent of cuRobo options."""
    from moveit_msgs.action import MoveGroup
    from rclpy.action import ActionClient

    client = ActionClient(node, MoveGroup, args.move_action)
    if not client.wait_for_server(timeout_sec=float(args.service_timeout_s)):
        raise TimeoutError(f"action server unavailable: {args.move_action}")

    goal = MoveGroup.Goal()
    goal.request.group_name = args.group_name
    goal.request.workspace_parameters.header.frame_id = args.base_frame
    goal.request.workspace_parameters.header.stamp = node.get_clock().now().to_msg()
    goal.request.workspace_parameters.min_corner.x = float(args.workspace_min[0])
    goal.request.workspace_parameters.min_corner.y = float(args.workspace_min[1])
    goal.request.workspace_parameters.min_corner.z = float(args.workspace_min[2])
    goal.request.workspace_parameters.max_corner.x = float(args.workspace_max[0])
    goal.request.workspace_parameters.max_corner.y = float(args.workspace_max[1])
    goal.request.workspace_parameters.max_corner.z = float(args.workspace_max[2])
    goal.request.start_state = _robot_state_from_positions(
        [start_joint_state[name] for name in RIGHT_ARM_JOINTS])
    goal.request.goal_constraints = [
        _constraints_for_joints(RIGHT_ARM_JOINTS, target_joints, tol=0.01)
    ]
    goal.request.num_planning_attempts = int(args.planning_attempts)
    goal.request.allowed_planning_time = float(args.allowed_planning_time_s)
    goal.request.max_velocity_scaling_factor = float(args.velocity_scaling)
    goal.request.max_acceleration_scaling_factor = float(args.acceleration_scaling)
    goal.planning_options.plan_only = bool(plan_only)
    goal.planning_options.look_around = False
    goal.planning_options.replan = False
    if collision_objects:
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.world.collision_objects = list(collision_objects)

    _candidate_scene_diff(goal, args)
    future = client.send_goal_async(goal)
    import rclpy

    rclpy.spin_until_future_complete(node, future, timeout_sec=float(args.service_timeout_s))
    handle = future.result() if future.done() else None
    if handle is None or not handle.accepted:
        raise RuntimeError("MoveGroup goal rejected")
    _register_active_goal(node, handle)
    result_future = handle.get_result_async()
    timeout = float(args.allowed_planning_time_s) + float(args.service_timeout_s) + 30.0
    rclpy.spin_until_future_complete(node, result_future, timeout_sec=timeout)
    if not result_future.done() or result_future.result() is None:
        raise TimeoutError("MoveGroup result timed out")
    result = result_future.result().result
    error_code = int(result.error_code.val)
    try:
        joint_trajectory = result.planned_trajectory.joint_trajectory
        trajectory_points = len(joint_trajectory.points)
        trajectory = _trajectory_payload(joint_trajectory)
    except Exception:
        trajectory_points = 0
        trajectory = None
    payload = {
        "error_code": error_code,
        "success": error_code == 1,
        "plan_only": True,
        "trajectory_points": trajectory_points,
    }
    if trajectory is not None:
        payload["trajectory"] = trajectory
    return payload


def _move_group_trajectory(node, args, target_position, target_quat, start_joint_state,
                           collision_objects=None, plan_only=True, pos_tol=None, ori_tol=None,
                           planning_phase="approach", hand_attached=None):
    """Dispatch pose planning through the selected backend."""
    if args.planner == "ompl":
        return _ompl_plan_pose(node, args, target_position, target_quat,
                               start_joint_state, collision_objects=collision_objects,
                               plan_only=plan_only, pos_tol=pos_tol, ori_tol=ori_tol)
    if args.planner == "curobo":
        return _curobo_plan_pose(args, target_position, target_quat,
                                 start_joint_state, plan_only=plan_only,
                                 planning_phase=planning_phase, hand_attached=hand_attached)
    raise ValueError(f"Unsupported motion planner: {args.planner}")


def _curobo_plan_pose(args, target_position, target_quat, start_joint_state,
                      *, plan_only, planning_phase, hand_attached):
    if not plan_only:
        raise RuntimeError("cuRobo direct MoveGroup execution is unsupported")
    from curobo_motion_planner import get_planner, _hand_spheres
    hand_spheres = _hand_spheres(hand_attached) if hand_attached is not None else None
    return get_planner(args).plan_pose(
        start_joint_state, target_position, target_quat, args,
        phase=planning_phase, hand_spheres=hand_spheres)


def _ompl_plan_pose(node, args, target_position, target_quat, start_joint_state,
                    collision_objects=None, plan_only=True, pos_tol=None, ori_tol=None):
    """OMPL MoveGroup pose request and response."""
    from moveit_msgs.action import MoveGroup
    from rclpy.action import ActionClient

    client = ActionClient(node, MoveGroup, args.move_action)
    if not client.wait_for_server(timeout_sec=float(args.service_timeout_s)):
        raise TimeoutError(f"action server unavailable: {args.move_action}")

    goal = MoveGroup.Goal()
    goal.request.group_name = args.group_name
    goal.request.workspace_parameters.header.frame_id = args.base_frame
    goal.request.workspace_parameters.header.stamp = node.get_clock().now().to_msg()
    goal.request.workspace_parameters.min_corner.x = float(args.workspace_min[0])
    goal.request.workspace_parameters.min_corner.y = float(args.workspace_min[1])
    goal.request.workspace_parameters.min_corner.z = float(args.workspace_min[2])
    goal.request.workspace_parameters.max_corner.x = float(args.workspace_max[0])
    goal.request.workspace_parameters.max_corner.y = float(args.workspace_max[1])
    goal.request.workspace_parameters.max_corner.z = float(args.workspace_max[2])
    _extra = {k: v for k, v in start_joint_state.items() if k not in RIGHT_ARM_JOINTS}
    goal.request.start_state = _robot_state_from_positions(
        [start_joint_state[name] for name in RIGHT_ARM_JOINTS], extra_joint_state=_extra or None)
    goal.request.goal_constraints = [
        _constraints_for_pose(
            node,
            args.base_frame,
            args.link_name,
            target_position,
            target_quat,
            pos_tol if pos_tol is not None else args.position_tolerance_m,
            ori_tol if ori_tol is not None else args.orientation_tolerance_rad,
        )
    ]
    goal.request.num_planning_attempts = int(args.planning_attempts)
    goal.request.allowed_planning_time = float(args.allowed_planning_time_s)
    goal.request.max_velocity_scaling_factor = float(args.velocity_scaling)
    goal.request.max_acceleration_scaling_factor = float(args.acceleration_scaling)
    goal.planning_options.plan_only = bool(plan_only)
    goal.planning_options.look_around = False
    goal.planning_options.replan = False
    if collision_objects:
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.world.collision_objects = list(collision_objects)

    _candidate_scene_diff(goal, args)
    future = client.send_goal_async(goal)
    import rclpy

    rclpy.spin_until_future_complete(node, future, timeout_sec=float(args.service_timeout_s))
    handle = future.result() if future.done() else None
    if handle is None or not handle.accepted:
        raise RuntimeError("MoveGroup goal rejected")
    _register_active_goal(node, handle)
    result_future = handle.get_result_async()
    timeout = float(args.allowed_planning_time_s) + float(args.service_timeout_s) + 30.0
    rclpy.spin_until_future_complete(node, result_future, timeout_sec=timeout)
    if not result_future.done() or result_future.result() is None:
        raise TimeoutError("MoveGroup result timed out")
    result = result_future.result().result
    error_code = int(result.error_code.val)
    try:
        joint_trajectory = result.planned_trajectory.joint_trajectory
        trajectory_points = len(joint_trajectory.points)
        trajectory = _trajectory_payload(joint_trajectory)
    except Exception:
        trajectory = None
        trajectory_points = 0
    return {
        "success": error_code == 1 and trajectory_points > 0,
        "error_code": error_code,
        "plan_only": bool(plan_only),
        "trajectory_points": trajectory_points,
        "trajectory": trajectory,
    }


def _compute_cartesian_path(node, args, start_joint_state, waypoints, collision_objects=None, path_constraints=None, max_step_m=None, avoid_collisions=True):
    from moveit_msgs.srv import GetCartesianPath

    client = node.create_client(GetCartesianPath, args.cartesian_path_service)
    if not client.wait_for_service(timeout_sec=float(args.service_timeout_s)):
        raise TimeoutError(f"service unavailable: {args.cartesian_path_service}")
    request = GetCartesianPath.Request()
    request.header.frame_id = args.base_frame
    request.header.stamp = node.get_clock().now().to_msg()
    _extra = {k: v for k, v in start_joint_state.items() if k not in RIGHT_ARM_JOINTS}
    request.start_state = _robot_state_from_positions(
        [start_joint_state[name] for name in RIGHT_ARM_JOINTS], extra_joint_state=_extra or None)
    _attach_candidate_to_state(request.start_state, args)
    request.group_name = args.group_name
    request.link_name = args.link_name
    request.waypoints = list(waypoints)
    request.max_step = float(max_step_m if max_step_m is not None else args.cartesian_max_step_m)
    request.jump_threshold = float(args.cartesian_jump_threshold)
    request.prismatic_jump_threshold = float(args.cartesian_prismatic_jump_threshold)
    request.revolute_jump_threshold = float(args.cartesian_revolute_jump_threshold)
    request.avoid_collisions = bool(avoid_collisions)
    request.path_constraints = (
        path_constraints
        if path_constraints is not None
        else _orientation_constraints_for_pose(node, args.base_frame, args.link_name, waypoints[-1].orientation, args.final_orientation_tolerance_rad)
    )
    future = client.call_async(request)
    import rclpy

    rclpy.spin_until_future_complete(node, future, timeout_sec=float(args.service_timeout_s) + float(args.allowed_planning_time_s))
    node.destroy_client(client)
    if not future.done() or future.result() is None:
        raise TimeoutError(f"timed out calling {args.cartesian_path_service}")
    response = future.result()
    error_code = int(response.error_code.val)
    payload = {
        "error_code": error_code,
        "success": error_code == 1 and float(response.fraction) > 0.99,
        "fraction": float(response.fraction),
    }
    if error_code == 1 and response.fraction > 0.0:
        payload["trajectory"] = _trajectory_payload(
            response.solution.joint_trajectory,
            reference_positions=[start_joint_state[name] for name in RIGHT_ARM_JOINTS],
        )
    return payload


def _send_move_group(node, args, target_position, target_quat, start_joint_state, collision_objects=None):
    return _move_group_trajectory(
        node,
        args,
        target_position,
        target_quat,
        start_joint_state,
        collision_objects=collision_objects,
        plan_only=not bool(args.execute),
    )


def _parse_floats(value, count, field):
    parts = [float(part.strip()) for part in str(value).replace(";", ",").split(",") if part.strip()]
    if len(parts) != count:
        raise ValueError(f"{field} must contain {count} comma-separated numbers")
    return np.asarray(parts, dtype=np.float64)


def _parse_via_joints(items):
    """解析 --via-joints 重复参数为 [{"name": str, "joints": [7 floats]}]。

    每项 'label:j1,...,j7' 或 'j1,...,j7'; label 不含逗号才视为标签。
    """
    parsed = []
    for raw in items or []:
        if raw is None:
            continue
        text = str(raw).strip()
        if not text:
            continue
        name, sep, rest = text.partition(":")
        if not sep or "," in name:
            name, rest = "", text
        joints = _parse_floats(rest, 7, "--via-joints")
        parsed.append({"name": name.strip(), "joints": [float(v) for v in joints]})
    return parsed


def _select_result_target(result_path,index,transform,accepted_frames):
    raw,path=load_result(result_path)
    result=normalize_result(raw,transform)
    i=int(index)
    p=np.asarray(result.get('gripper_translations',result.get('translations')))[i]
    r=np.asarray(result.get('gripper_rotations',result.get('rotations')))[i]
    return p,quaternion_xyzw_from_wxyz(_quat_wxyz_from_matrix(r)),str(path),i,raw.get('pose_frame','result'),raw.get('pose_frame','result') not in accepted_frames



def _quat_wxyz_from_matrix(matrix):
    from openarm_real_safety_common import quaternion_wxyz_from_matrix

    return quaternion_wxyz_from_matrix(matrix)


def _quat_xyzw_from_matrix(matrix):
    return quaternion_xyzw_from_wxyz(_quat_wxyz_from_matrix(matrix))


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description="OpenArm planning scene + MoveIt plan/execute")
    parser.add_argument("--transform", type=Path, default=DEFAULT_TRANSFORM)
    parser.add_argument("--pointcloud", type=Path, default=DEFAULT_POINTCLOUD)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT_DIR / "openarm_real_moveit_plan_report.json")
    parser.add_argument("--base-frame", default="world")
    parser.add_argument("--transform-target-frame-alias", default="openarm_world")
    parser.add_argument("--group-name", default="right_arm")
    parser.add_argument("--link-name", default="openarm_right_hand_tcp")
    parser.add_argument("--move-action", default="/move_action")
    parser.add_argument("--apply-planning-scene", default="/apply_planning_scene")
    parser.add_argument("--moveit-namespace", default="",
                        help="Dedicated move_group namespace for an isolated planning worker")
    parser.add_argument("--service-timeout-s", type=float, default=5.0)
    parser.add_argument("--tf-timeout-s", type=float, default=5.0)
    parser.add_argument("--table-thickness-m", type=float, default=0.04)
    parser.add_argument("--table-padding-m", type=float, default=0.0)
    parser.add_argument("--table-robot-side-trim-m", type=float, default=0.0,
                        help="桌面盒朝机器人侧的裁剪. 真实桌面延伸到基座旁(x≈0), "
                             "本裁剪会移除该侧碰撞检查, 增大值需评估真实撞桌风险")
    parser.add_argument("--no-auto-obstacles", action="store_true")
    parser.add_argument("--obstacle-min-height-m", type=float, default=0.04)
    parser.add_argument("--obstacle-max-height-m", type=float, default=0.60)
    parser.add_argument("--obstacle-voxel-size-m", type=float, default=0.035)
    parser.add_argument("--obstacle-padding-m", type=float, default=0.035)
    parser.add_argument("--obstacle-min-points", type=int, default=80)
    parser.add_argument("--obstacle-min-size-m", type=float, default=0.04)
    parser.add_argument("--obstacle-max-count", type=int, default=20)
    parser.add_argument("--obstacle-xy-margin-m", type=float, default=0.02)
    parser.add_argument("--obstacle-min-height-span-m", type=float, default=0.02)
    parser.add_argument(
        "--keep-gray-obstacle-clusters",
        action="store_true",
        help="Keep gray high clusters as collision objects; default rejects them as likely robot point-cloud residuals.",
    )
    parser.add_argument(
        "--target-obstacle-policy",
        choices=("fail", "allow", "exclude"),
        default="allow",
        help="Keep the target obstacle active until the explicit hand-closing phase; exclude is legacy and unsafe.",
    )
    parser.add_argument("--planner", choices=("ompl", "curobo"), default="ompl")
    parser.add_argument("--collision-policy", choices=("legacy", "strict_grasp_v1"),
                        default="legacy", help="Phase-aware strict grasp planning with final-insert segment; "
                             "executable on the real robot (report flagged execution_eligible)")
    parser.add_argument(
        "--gpu-contact-threshold-m",
        type=float,
        default=0.003,
        help="O6 real-mesh to point-cloud collision clearance in metres (default: 0.003).",
    )
    parser.add_argument("--no-apply-scene", action="store_true")
    parser.add_argument("--scene-transport", choices=("auto", "service", "topic", "none"), default="auto")
    parser.add_argument("--collision-object-topic", default="/collision_object")
    parser.add_argument("--planning-scene-topic", default="/planning_scene")
    parser.add_argument("--scene-publish-s", type=float, default=1.0)
    parser.add_argument("--scene-only", action="store_true", help="Only apply the calibrated table collision object, then exit")
    parser.add_argument("--target-pose", help="x,y,z,qx,qy,qz,qw in base frame")
    parser.add_argument("--relative-z", type=float, default=0.03, help="Default target: current EE pose shifted upward by this amount")
    parser.add_argument("--result", type=Path, help="Use a grasp candidate from result.pkl/result_sim_playback.pkl")
    parser.add_argument("--candidate-index", type=int, default=0)
    parser.add_argument("--pregrasp-offset-m", type=float, default=0.10)
    parser.add_argument("--final-approach-offset-m", type=float, default=0.03)
    parser.add_argument("--lift-height-m", type=float, default=0.0,
                        help=">0 启用抬升段: 从抓取位沿世界+Z 抬升该高度(携物撤离)")
    parser.add_argument("--grasp-hold-s", type=float, default=2.0,
                        help="抓取静止段时长(秒), 期间执行手部闭合(手部角度记录在报告)")
    parser.add_argument("--cartesian-path-service", default="/compute_cartesian_path")
    parser.add_argument("--cartesian-max-step-m", type=float, default=0.01)
    parser.add_argument("--cartesian-jump-threshold", type=float, default=0.0)
    parser.add_argument("--cartesian-prismatic-jump-threshold", type=float, default=0.0)
    parser.add_argument("--cartesian-revolute-jump-threshold", type=float, default=0.0)
    parser.add_argument("--final-orientation-tolerance-rad", type=float, default=0.10)
    parser.add_argument("--max-cartesian-step-m", type=float, default=0.05)
    parser.add_argument("--allow-large-motion", action="store_true")
    parser.add_argument("--min-table-clearance-m", type=float, default=0.03)
    parser.add_argument("--position-tolerance-m", type=float, default=0.03)
    parser.add_argument("--orientation-tolerance-rad", type=float, default=0.45,
                        help="OMPL 段(pregrasp/approach回退)目标姿态容差: 过大(3.14)时手以任意"
                             "姿态到达, 导致 Cartesian 接近段需大幅旋转而失败, 且 fallback 终态"
                             "姿态偏离模型预测 → 接触中心对不准抓取点")
    parser.add_argument("--two-stage", action="store_true",
                        help="两段式(pregrasp 退5cm + 直线接近). 默认单段直达抓取位"
                             "(接触中心对准抓取点, 目标物保留碰撞场景 — 预闭合间隙包住物体不接触)")
    parser.add_argument("--start-joints", type=str, default="",
                        help="显式起始关节角(逗号分隔7值). fake 全零起始手部与真实桌面物理相交"
                             "(invalid start state), 预览规划应传安全 home 位; 真机执行不传"
                             "(用真机实际关节态, 但须先确保真机臂在安全位)")
    parser.add_argument("--via-route-plan", default="", help="已保存的完整前置链路轨迹 JSON")
    parser.add_argument("--via-joints", action="append", default=[],
                        help="中间位置(可重复): 'label:j1,...,j7' 或 'j1,...,j7'(7值弧度). "
                             "规划时机械臂先依次精确到达这些关节位形(逐段 OMPL+碰撞检查), "
                             "再执行后续抓取规划; 各段合并进组合轨迹并登记 segments.via_N, "
                             "仿真预览与真机执行消费同一份轨迹")
    parser.add_argument("--allow-hand-object-contact", dest="allow_hand_object_contact",
                        action="store_true", default=True,
                        help="ACM 豁免 手部×目标簇(夹持=受控接触, 默认开): 手部进入"
                             "目标局部包络的穿透 <= --target-penetration-limit-m; "
                             "包络外目标簇点在路径段严格检查")
    parser.add_argument("--no-allow-hand-object-contact", dest="allow_hand_object_contact",
                        action="store_false",
                        help="恢复旧语义: 到位阶段手×目标物零接触(4553bd6 行为), "
                             "即目标局部包络穿透上限强制取 0(零进入)")
    parser.add_argument("--gpu-feedback-retries", type=int, default=0,
                        help="GPU 路径段擦碰回喂重试次数(默认 0=旧行为直接判死). "
                             ">0 时把每次碰点做成临时球体障碍并入下一轮 OMPL 的 "
                             "scene_diff, 引导绕行而非判死候选")
    parser.add_argument("--gpu-feedback-sphere-m", type=float, default=0.05,
                        help="回喂球体半径(m), 默认 0.05")
    parser.add_argument("--target-envelope-radius-m", type=float, default=0.06,
                        help="目标局部包络半径(m): 抓取中心邻域内目标簇点的凸包, "
                             "默认 0.06 (实验定稿: 物体尺度包络, 见 "
                             ".maintenance/penetration-limit-20260919)")
    parser.add_argument("--target-penetration-limit-m", type=float, default=0.020,
                        help="手部进入目标局部包络的穿透上限(m), 默认 0.020; "
                             "--no-allow-hand-object-contact 时强制取 0(零进入)")
    parser.add_argument("--no-orientation-projection", action="store_true",
                        help="关闭姿态投影(默认开: 模型姿态不在臂可达流形内时, "
                             "用臂在该位置能实现的最近可达姿态替换, 保持抓取位置不变)")
    parser.add_argument("--planning-attempts", type=int, default=10)
    parser.add_argument("--allowed-planning-time-s", type=float, default=10.0)
    parser.add_argument("--command-timeout-s", type=float, default=120.0)
    parser.add_argument("--velocity-scaling", type=float, default=0.03)
    parser.add_argument("--acceleration-scaling", type=float, default=0.03)
    parser.add_argument("--workspace-min", type=float, nargs=3, default=[-1.5, -1.5, -0.5])
    parser.add_argument("--workspace-max", type=float, nargs=3, default=[1.5, 1.5, 1.5])
    parser.add_argument("--execute", action="store_true", help="Execute after planning; default is plan-only")
    parser.add_argument("--confirm-real-motion", action="store_true", help="Required with --execute")
    parser.add_argument('--projection-mode',choices=('disabled','constrained'),default='disabled')
    parser.add_argument('--max-projection-deg',type=float,default=20.)
    parser.add_argument('--projection-only',action='store_true')
    parser.add_argument('--validation-only',action='store_true')
    parser.add_argument('--manual-collision-review', action='store_true',
                        help='Skip strict full-path and combined-trajectory collision review; operator reviews before execution')
    args=parser.parse_args(argv)
    namespace = args.moveit_namespace.strip("/")
    if namespace:
        if args.execute:
            parser.error("isolated planning workers are plan-only")
        if not all(part.replace("_", "").isalnum() for part in namespace.split("/")):
            parser.error("moveit-namespace must contain only ROS name components")
        for field in ("move_action", "apply_planning_scene", "cartesian_path_service",
                      "collision_object_topic", "planning_scene_topic"):
            setattr(args, field, f"/{namespace}/{getattr(args, field).lstrip('/')}")
    args.get_planning_scene = f"/{namespace}/get_planning_scene" if namespace else "/get_planning_scene"
    args.check_state_validity = f"/{namespace}/check_state_validity" if namespace else "/check_state_validity"
    args.compute_ik = f"/{namespace}/compute_ik" if namespace else "/compute_ik"
    if not 0<=args.max_projection_deg<=20:parser.error('max-projection-deg must be within 0..20')
    if args.validation_only and args.execute:parser.error('validation-only cannot execute')
    if args.manual_collision_review and args.collision_policy != 'strict_grasp_v1':
        parser.error('manual collision review requires strict_grasp_v1')
    if args.manual_collision_review and args.execute:
        parser.error('manual collision review requires platform operator confirmation before execution')
    if args.collision_policy == 'strict_grasp_v1':
        if not args.result:
            parser.error('strict_grasp_v1 requires --result')
        if args.two_stage:
            parser.error('strict_grasp_v1 requires IK-first single-stage planning (no --two-stage)')
    return args


# ---------- 急停: 活动轨迹目标的注册与取消 ----------
_ACTIVE_GOAL = {"node": None, "handle": None}


def _register_active_goal(node, handle):
    _ACTIVE_GOAL["node"] = node
    _ACTIVE_GOAL["handle"] = handle


def _cancel_active_goal(timeout_s=2.0):
    """同步取消当前已提交的轨迹目标(用于异常路径, 非信号上下文)."""
    import rclpy
    handle = _ACTIVE_GOAL.get("handle")
    node = _ACTIVE_GOAL.get("node")
    if handle is None or node is None:
        return False
    try:
        cf = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(node, cf, timeout_sec=timeout_s)
        return bool(cf.done())
    except Exception:
        return False


def _signal_cancel_handler(signum, frame):
    """SIGTERM/SIGINT 处理: 默认行为进程即刻死亡, 已提交的控制器目标继续执行.

    这里先把取消请求发出去(cancel_goal_async 会同步经 DDS 发送), 稍候后强退."""
    try:
        handle = _ACTIVE_GOAL.get("handle")
        if handle is not None:
            handle.cancel_goal_async()
    except Exception:
        pass
    time.sleep(1.0)  # 留给 DDS 发出取消请求
    os._exit(130)


def _install_signal_handlers():
    import signal
    for sig in (signal.SIGTERM, signal.SIGINT):
        try:
            signal.signal(sig, _signal_cancel_handler)
        except (ValueError, OSError):
            pass


_PROGRESS_CONTEXT = {}


def emit_progress(stage, **fields):
    print('VLG_PROGRESS ' + json.dumps({**_PROGRESS_CONTEXT, **fields, 'stage': stage},
                                       ensure_ascii=False), flush=True)


def _ompl_scene_objects(args, active_obstacle_boxes):
    """Keep OMPL's existing MoveIt obstacle scene, including the target hull."""
    return ([_make_obstacle_object(args.base_frame, box)
             for box in active_obstacle_boxes], False)


def _strict_hand_contact_exemptions(active_obstacle_boxes, phase):
    """Only the selected target may touch the hand, after the approach."""
    if phase not in ('transit', 'approach', 'final_insert', 'closing', 'carry'):
        raise ValueError(f'Unknown collision phase: {phase}')
    if phase in ('transit', 'approach'):
        return []
    return sorted(box['id'] for box in active_obstacle_boxes
                  if box['id'] == 'strict_grasp_target')


def _set_strict_hand_contact_phase(node, args, active_obstacle_boxes, phase):
    # Clear stale permissions even after an interrupted older planner.
    ids = sorted({'calibrated_table'} | {box['id'] for box in active_obstacle_boxes})
    _allow_hand_object_contact(node, ids, args, allowed=False)
    allowed = _strict_hand_contact_exemptions(active_obstacle_boxes, phase)
    if allowed:
        _allow_hand_object_contact(node, allowed, args, allowed=True)
    return allowed


def _curobo_scene_objects(args, active_obstacle_boxes, snapshot,
                          collision_table, strict_target_world, grasp_pos,
                          strict_checker):
    """Prepare cuRobo's world and its separate MoveIt validation scene."""
    args._curobo_scene = (collision_table, snapshot)
    if strict_checker is not None:
        args._curobo_target_points = strict_target_world.tolist()
        args._curobo_target_focus = np.asarray(grasp_pos, dtype=float).tolist()
    # The shared MoveIt validator applies the same phase-specific target
    # policy for both backends; cuRobo still owns its separate search world.
    objects = [_make_obstacle_object(args.base_frame, box)
               for box in active_obstacle_boxes]
    return objects, False


def _planner_scene_objects(args, active_obstacle_boxes, snapshot,
                           collision_table, strict_target_world, grasp_pos,
                           strict_checker):
    if args.planner == 'ompl':
        return _ompl_scene_objects(args, active_obstacle_boxes)
    if args.planner == 'curobo':
        return _curobo_scene_objects(
            args, active_obstacle_boxes, snapshot, collision_table,
            strict_target_world, grasp_pos, strict_checker)
    raise ValueError(f"Unsupported motion planner: {args.planner}")


def _planner_gpu_feedback(args):
    """OMPL retry policy; cuRobo does not consume MoveIt feedback spheres."""
    if args.planner == 'ompl':
        retries = int(getattr(args, 'gpu_feedback_retries', 0))
    elif args.planner == 'curobo':
        retries = 0
    else:
        raise ValueError(f"Unsupported motion planner: {args.planner}")
    return {
        'enabled': retries > 0,
        'max_retries': retries,
        'sphere_radius_m': float(getattr(args, 'gpu_feedback_sphere_m', 0.05)),
        'attempts': [],
        'spheres_added': 0,
    }


def _search_strict_grasp_goal(node, args, strict_checker, q_target, grasp_pos,
                              grasp_pos_cc, approach_axis, grasp_rot, cc_offset,
                              pre_hand, checks, *, active_obstacle_boxes):
    """Find a strict approach goal and the deepest legal insertion endpoint."""
    trials = []
    for retreat_m in np.arange(
            0.0, min(.080, float(args.pregrasp_offset_m)) + .0001, .004):
        trial_q = (q_target if retreat_m < 1e-9 else
                   _solve_hand_pose_fast(node, args,
                       grasp_pos_cc - approach_axis * retreat_m,
                       grasp_rot, cc_offset))
        if trial_q is None:
            checks.append({'retreat_m': round(float(retreat_m), 4),
                           'reason': 'ik_failed'})
            continue
        clear = strict_checker.check(trial_q, pre_hand, phase='approach')
        insert_clear = strict_checker.check(trial_q, pre_hand, phase='final_insert')
        moveit_check = _check_moveit_states(node, args, [trial_q])
        collision_free = bool(clear['collision_free'] and moveit_check['valid'])
        trial = {
            'retreat_m': round(float(retreat_m), 4),
            'collision_free': collision_free,
            'pointcloud_collision_free': clear['collision_free'],
            'moveit_check': moveit_check,
            'final_insert_pointcloud_free': insert_clear['collision_free'],
            'final_insert_free': None if insert_clear['collision_free'] else False,
            'violations': clear['violations'][:2]}
        checks.append(trial)
        trials.append((retreat_m, trial_q, trial))
        if collision_free:
            break
    else:
        return None, None, None

    # Reuse the solved trials, from deepest contact to the safe approach goal.
    # Switch the ACM once for this pass; only hand-target contact is permitted.
    # Always restore strict approach permissions before OMPL or any error exits.
    try:
        _set_strict_hand_contact_phase(
            node, args, active_obstacle_boxes, 'final_insert')
        for insert_retreat, insert_q, trial in trials:
            if not trial['final_insert_pointcloud_free']:
                continue
            insert_check = _check_moveit_states(node, args, [insert_q])
            trial['final_insert_moveit_check'] = insert_check
            trial['final_insert_free'] = bool(insert_check['valid'])
            if trial['final_insert_free']:
                insert_target = (insert_retreat, insert_q,
                                 grasp_pos - approach_axis * insert_retreat)
                return trial_q, retreat_m, insert_target
        raise RuntimeError('no MoveIt-valid final-insert endpoint within retreat search')
    finally:
        _set_strict_hand_contact_phase(
            node, args, active_obstacle_boxes, 'approach')


def _prepare_strict_carry_hand(node, args, strict_checker, grasp_hand_angles, report,
                               arm_positions, pre_hand):
    """Attach the calibrated closed hand; validate its sweep when enabled."""
    if strict_checker is None:
        return None, None
    from strict_grasp_collision import hand_joint_values
    if grasp_hand_angles is None or len(grasp_hand_angles) != 6:
        report['failure_stage'] = 'strict_close_missing_hand_pose'
        raise RuntimeError('strict grasp requires six final O6 hand angles')
    close_hand = hand_joint_values(grasp_hand_angles)
    if not _POST_GRASP_COLLISION_CHECKS_ENABLED:
        closed_attached = _o6_attached_collision_object(close_hand)
        _apply_attached_collision_object(node, closed_attached, args)
        args._o6_attached = closed_attached
        report['moveit_closing_check'] = _disabled_post_grasp_check('closing')
        return close_hand, closed_attached
    steps = max(1, int(np.ceil(max(abs(close_hand[k] - pre_hand[k])
                                    for k in close_hand) / .02)))
    original_attached = args._o6_attached
    checked = 0
    try:
        for step in range(steps + 1):
            alpha = step / steps
            hand = {k: pre_hand[k] + alpha * (v - pre_hand[k])
                    for k, v in close_hand.items()}
            args._o6_attached = _o6_attached_collision_object(hand)
            check = _check_moveit_states(node, args, [arm_positions])
            checked += check['checked']
            if not check['valid']:
                report['moveit_closing_check'] = {**check, 'checked': checked,
                    'phase': 'closing', 'hand_fraction': alpha,
                    'max_hand_joint_step_rad': .02}
                report['failure_stage'] = 'closing_mesh_collision'
                raise RuntimeError('closing hand collides with non-target mesh or robot')
        closed_attached = args._o6_attached
        _apply_attached_collision_object(node, closed_attached, args)
    except BaseException:
        args._o6_attached = original_attached
        raise
    report['moveit_closing_check'] = {'valid': True, 'checked': checked,
        'phase': 'closing', 'max_hand_joint_step_rad': .02}
    return close_hand, closed_attached


def _disabled_post_grasp_check(phase):
    return {'phase': phase, 'valid': None, 'collision_free': None,
            'checked': 0, 'skipped': True, 'collision_check': 'disabled',
            'reason': 'post_grasp_collision_checks_temporarily_disabled'}


def _lift_cartesian_path(node, args, state_map, lift_pos, target_quat, collision_objects, constraints):
    result = _compute_cartesian_path(
        node, args, state_map, [_pose_msg(lift_pos, target_quat)],
        collision_objects=collision_objects, path_constraints=constraints,
        avoid_collisions=_POST_GRASP_COLLISION_CHECKS_ENABLED)
    if not _POST_GRASP_COLLISION_CHECKS_ENABLED and not result.get('success'):
        # A collision-checking fallback would silently re-enable rejection.
        raise RuntimeError(
            'lift kinematic Cartesian path failed with collision checking disabled '
            f"(fraction {result.get('fraction')}, error {result.get('error_code')})")
    return result


def _check_moveit_path(node, args, positions, max_joint_step=.01):
    """Validate interpolation as well as waypoints with the current hand/ACM."""
    dense = []
    for row in positions:
        q = np.asarray(row, dtype=float)
        if dense:
            previous = np.asarray(dense[-1], dtype=float)
            steps = max(1, int(np.ceil(np.max(np.abs(q - previous)) / max_joint_step)))
            dense.extend((previous + (q - previous) * (k / steps)).tolist()
                         for k in range(1, steps + 1))
        else:
            dense.append(q.tolist())
    if not dense:
        raise ValueError('cannot validate an empty collision path')
    return {**_check_moveit_states(node, args, dense),
            'max_joint_step_rad': max_joint_step}


def main(argv=None):
    args = parse_args(argv)
    if args.result:
        _PROGRESS_CONTEXT.update(candidate_index=int(args.candidate_index),
                                 phase='projected' if args.projection_only else 'original')
    obstacle_max_count = (max(80, args.obstacle_max_count)
                          if args.collision_policy == 'strict_grasp_v1'
                          else args.obstacle_max_count)
    if args.execute and not args.confirm_real_motion:
        raise SystemExit("--execute requires --confirm-real-motion")
    if args.velocity_scaling > 0.1 or args.acceleration_scaling > 0.1:
        raise SystemExit("velocity/acceleration scaling must be <= 0.1 for this safety script")

    emit_progress('preparing_scene')
    transform, transform_payload = load_transform(args.transform)
    _strict_target_table_points = None
    _strict_target_mesh = None
    _strict_target_mesh_report = None
    _strict_target_completion = None
    if args.result:
        _raw,_=load_result(args.result)
        transform,transform_payload=resolve_transform(_raw,transform_payload,explicit=True)
        if args.collision_policy == 'strict_grasp_v1':
            _validation = _raw.get('validation_context') or {}
            if _validation.get('frame', 'table') not in ('table', 'result'):
                raise ValueError('strict target points must be in the saved table frame')
            _strict_target_table_points = np.asarray(
                _validation.get('object_points', []), dtype=np.float64).reshape(-1, 3)
    if args.collision_policy == 'strict_grasp_v1' and _strict_target_table_points is None:
        raise ValueError('strict grasp requires a saved target instance')
    target_frame = str(transform_payload.get("target_frame", ""))
    if target_frame not in (args.base_frame, args.transform_target_frame_alias):
        raise SystemExit(
            f"transform target_frame={target_frame!r} does not match base_frame={args.base_frame!r} "
            f"or alias={args.transform_target_frame_alias!r}"
        )
    points_table, colors = read_ply_points_and_colors(args.pointcloud)
    from pointcloud_table import table_from_cloud
    table = table_from_cloud(
        points_table,
        transform,
        xy_padding=args.table_padding_m,
        thickness=args.table_thickness_m,
        colors=colors,
        prefer_gray_surface=True,
        robot_side_trim_m=args.table_robot_side_trim_m,
    )
    if args.collision_policy == 'strict_grasp_v1':
        from openarm_real_safety_common import (
            target_collision_mesh_from_points, complete_target_instance_points,
            load_matching_depth_observations)
        _strict_depth_observations = load_matching_depth_observations(
            args.result.expanduser().resolve().parent / 'request.pkl', points_table)
        _strict_target_mesh, _strict_target_mesh_report = target_collision_mesh_from_points(
            _strict_target_table_points, transform)
        if _strict_target_mesh is None:
            raise ValueError(f'strict target collision mesh failed: {_strict_target_mesh_report}')
        _strict_target_table_points, _strict_target_completion = complete_target_instance_points(
            points_table, _strict_target_table_points, _strict_target_mesh)
    if args.no_auto_obstacles:
        obstacle_boxes = []
        obstacle_report = {"enabled": False, "objects": []}
    else:
        # 目标物保护点: 当前候选的抓取点(世界系) — 含它的聚类簇不因灰色被拒
        # (灰色过滤本意剔除机器人残留, 但目标物也可能偏灰, 误杀会让物体
        #  完全缺席碰撞检测 → 手直接穿物)
        _protect_points = None
        if args.result:
            try:
                _pr, _ = load_result(args.result.expanduser().resolve())
                _pt = _pr.get("gripper_translations", _pr.get("translations"))
                if _pt is not None:
                    _pt = np.asarray(_pt, dtype=np.float64)
                    _pi = int(args.candidate_index or 0)
                    if 0 <= _pi < len(_pt):
                        _p = _pt[_pi]
                        if str(_pr.get("pose_frame", "result")) not in (args.base_frame, "world", "openarm_world"):
                            _p = transform[:3, :3] @ _p + transform[:3, 3]
                        _protect_points = [_p]
            except Exception:
                _protect_points = None
        obstacle_boxes, obstacle_report = obstacle_boxes_from_points(
            points_table,
            transform,
            table,
            colors=colors,
            min_height=args.obstacle_min_height_m,
            max_height=args.obstacle_max_height_m,
            voxel_size=args.obstacle_voxel_size_m,
            padding=(min(args.obstacle_padding_m, .005)
                     if args.collision_policy == 'strict_grasp_v1'
                     else args.obstacle_padding_m),
            min_points=args.obstacle_min_points,
            min_size=(min(args.obstacle_min_size_m, .01)
                      if args.collision_policy == 'strict_grasp_v1'
                      else args.obstacle_min_size_m),
            max_count=obstacle_max_count,
            xy_margin=args.obstacle_xy_margin_m,
            min_height_span=args.obstacle_min_height_span_m,
            reject_gray_clusters=(not args.keep_gray_obstacle_clusters
                                  and args.collision_policy != 'strict_grasp_v1'),
            protect_points=_protect_points,
            exclude_points=_strict_target_table_points,
            max_mesh_span=(.10 if args.collision_policy == 'strict_grasp_v1' else None),
            mesh_surface_voxel_size=(.006 if args.collision_policy == 'strict_grasp_v1'
                                     else None),
            mesh_surface_method=('coherent' if args.collision_policy == 'strict_grasp_v1'
                                 else 'voxel'),
            noise_neighbor_radius_m=(.010 if args.collision_policy == 'strict_grasp_v1'
                                     else None),
            detect_upright_instances=(args.collision_policy == 'strict_grasp_v1'),
            depth_observations=(_strict_depth_observations
                                if args.collision_policy == 'strict_grasp_v1' else None),
        )
    if _strict_target_completion is not None:
        obstacle_report['target_instance_completion'] = _strict_target_completion
        obstacle_report['target_mesh_report'] = _strict_target_mesh_report
    table_surface_z = float(transform[:3, 3][2])
    from pointcloud_table import collision_geometry
    collision_table = collision_geometry(table, args.gpu_contact_threshold_m)

    import rclpy

    emit_progress('connecting_ros')
    rclpy.init(args=None)
    _install_signal_handlers()
    node = rclpy.create_node("openarm_real_moveit_plan_execute")
    report = {
        "schema_version":"vlg-plan-v2",
        "validation_only":bool(args.validation_only),
        "execution_eligible":not args.validation_only,
        "collision_review": {
            "mode": "manual" if args.manual_collision_review else "automatic",
            "skipped_checks": (["via_strict_path", "strict_grasp_path", "strict_combined_trajectory"]
                               if args.manual_collision_review else []),
        },
        "collision_policy":args.collision_policy,
        "planner": args.planner,
        "moveit_namespace": args.moveit_namespace,
        "timestamp": current_time_s(),
        "mode": "scene_only" if args.scene_only else ("execute" if args.execute else "plan_only"),
        "post_grasp_collision_checks": {
            "enabled": _POST_GRASP_COLLISION_CHECKS_ENABLED,
            "disabled_phases": ([] if _POST_GRASP_COLLISION_CHECKS_ENABLED else ['closing', 'lift']),
        },
        "base_frame": args.base_frame,
        "transform": str(Path(args.transform).expanduser().resolve()),
        "pointcloud": str(Path(args.pointcloud).expanduser().resolve()),
        "table_collision": {
            "id": "calibrated_table",
            "position": table["position"].tolist(),
            "quat_xyzw": table["quat_xyzw"].tolist(),
            "dimensions": table["dimensions"].tolist(),
            "surface_origin_z": table_surface_z,
        },
        "table_planning_geometry": collision_table,
        "obstacle_detection": obstacle_report,
    }
    _exempt_obstacle_ids = []  # ACM 豁免的目标簇 id; finally 恢复用(try 前初始化)
    try:
        table_object = _make_mesh_object(args.base_frame, "calibrated_table", collision_table)
        if args.scene_only:
            active_obstacle_boxes = list(obstacle_boxes)
            obstacle_objects = [_make_obstacle_object(args.base_frame, box) for box in active_obstacle_boxes]
            active_ids = {box["id"] for box in active_obstacle_boxes}
            remove_objects = [
                _make_remove_object(args.base_frame, f"auto_obstacle_{index:03d}")
                for index in range(int(obstacle_max_count))
                if f"auto_obstacle_{index:03d}" not in active_ids
            ]
            o6_attached = _o6_attached_collision_object(_O6_PRESHAPE_FALLBACK)
            scene_objects = [table_object] + obstacle_objects
            scene_diff_objects = remove_objects + scene_objects
            report["scene_collision_object_ids"] = [obj.id for obj in scene_objects]
            report["scene_removed_collision_object_ids"] = [obj.id for obj in remove_objects]
            if not args.no_apply_scene:
                report["planning_scene_transport"] = _apply_planning_scene_with_fallback(node, scene_diff_objects, args)
                _apply_attached_collision_object(node, o6_attached, args)
                report["o6_collision_model"] = "attached_mesh_12_convex_hulls"
                report["planning_scene_applied"] = True
            else:
                report["planning_scene_applied"] = False
                report["planning_scene_transport"] = {"transport": "disabled"}
            report["ok"] = True
            report["scene_only"] = True
            return_code = 0
            raise _SceneOnlyComplete()

        current_pos, current_quat = _lookup_current_pose(node, args.base_frame, args.link_name, args.tf_timeout_s)
        _saved_route = None
        if args.via_route_plan:
            # Fixed transit route: its saved zero start is authoritative for planning.
            with open(args.via_route_plan, encoding="utf-8") as _route_file:
                _saved_route = json.load(_route_file)
            _start = np.asarray(_saved_route["start_joints"], dtype=float)
            if _start.shape != (7,) or not np.isfinite(_start).all():
                raise ValueError("saved route start is invalid")
            start_joint_state = dict(zip(RIGHT_ARM_JOINTS, _start.tolist()))
            report["start_joint_state_source"] = "saved_route"
        elif args.start_joints:
            _sj = _parse_floats(args.start_joints, 7, "--start-joints")
            start_joint_state = {name: float(v) for name, v in zip(RIGHT_ARM_JOINTS, _sj)}
            report["start_joint_state_source"] = "cli_override"
        else:
            start_joint_state = _wait_joint_state(node, args.service_timeout_s)
        report["current_pose"] = {"position": current_pos.tolist(), "quat_xyzw": current_quat.tolist()}
        report["start_joint_state"] = start_joint_state

        target_source = "relative_z"
        if args.target_pose:
            parsed = _parse_floats(args.target_pose, 7, "--target-pose")
            target_pos = parsed[:3]
            target_quat = parsed[3:]
            target_quat = target_quat / max(np.linalg.norm(target_quat), 1e-12)
            target_source = "target_pose"
        elif args.result:
            target_pos, target_quat, result_path, candidate_index, pose_frame, transformed = _select_result_target(
                args.result,
                args.candidate_index,
                transform,
                {args.base_frame, args.transform_target_frame_alias, target_frame},
            )
            target_source = "result_candidate"
            report["result_source"] = result_path
            report["candidate_index"] = candidate_index
            report["result_pose_frame"] = pose_frame
            report["result_pose_transformed_to_base"] = transformed
        else:
            target_pos = current_pos + np.array([0.0, 0.0, float(args.relative_z)], dtype=np.float64)
            target_quat = current_quat.copy()

        active_obstacle_boxes = list(obstacle_boxes)
        report["planning"] = {
            "strategy": "single_target" if not args.result else "pregrasp_plus_final_approach",
        }
        o6_ps = None  # O6 预闭合手姿(--result 模式下按 候选抓型+宽度 查标定表)
        if args.result:
            result_path = args.result.expanduser().resolve()
            result, _ = load_result(result_path)
            result = normalize_result(result, transform)
            from o6_mapping.run_assets import file_digest,geometry_fingerprints
            report['run_id']=result.get('run_id')
            report['result_sha256']=file_digest(result_path)
            report['asset_fingerprints']=geometry_fingerprints()
            report['validation_only']=bool(args.validation_only or result.get('validation_only'))
            report['execution_eligible']=not report['validation_only'] and bool(result.get('run_id'))
            report['candidate_metadata']=(result.get('candidate_metadata') or [{}]*len(result.get('gripper_translations',[])))[int(args.candidate_index)]
            translations = result.get("gripper_translations", result.get("translations"))
            rotations = result.get("gripper_rotations", result.get("rotations"))
            approach_dirs = result.get("approach_dirs", result.get("grasp_dirs"))
            if translations is None or rotations is None:
                raise ValueError(f"{result_path}: missing gripper_translations/rotations")
            translations = np.asarray(translations, dtype=np.float64)
            rotations = np.asarray(rotations, dtype=np.float64)

            # O6 手指预闭合: 规划时手指不保持全开(全开会碰桌面), 设为中等闭合手姿
            try:
                _w = result.get("grasp_widths")
                _t = result.get("grasp_types")
                if _w is None or _t is None:
                    raise ValueError('O6 mapping requires candidate width and grasp type')
                _i = int(args.candidate_index or 0)
                _wv = float(_w[_i]) if _w is not None and _i < len(_w) else 0.04
                _gt = int(_t[_i]) if _t is not None and _i < len(_t) else 1
                o6_ps = _o6_preshape_angles(_wv, _gt)
                if not o6_ps:
                    o6_ps = dict(_O6_PRESHAPE_FALLBACK)
                report["o6_preshape"] = o6_ps
            except Exception as exc:
                raise ValueError(f'invalid O6 hand shape: {exc}') from exc
            if approach_dirs is not None:
                approach_dirs = np.asarray(approach_dirs, dtype=np.float64)
            idx = int(args.candidate_index)
            if idx < 0 or idx >= len(translations):
                raise IndexError(f"candidate index {idx} out of range")
            grasp_pos_cc = np.asarray(translations[idx], dtype=np.float64)  # 模型预测: 抓取接触中心(物体夹持中心)
            # gripper_rotations is the ContactGraspNet two-finger grasp frame.
            # Apply the full calibrated T_tcp_grasp; do not reinterpret it as a
            # hand/wrapper orientation.
            grasp_frame_R = np.asarray(rotations[idx], dtype=np.float64)
            _gt_int = _gt if isinstance(_gt, int) else 5
            o6_se3_info = None
            o6_se3_error = None
            try:
                o6_se3_info = _o6_calibrated_pose(
                    grasp_pos_cc, grasp_frame_R, _wv, _gt_int
                )
                grasp_R7 = np.asarray(
                    o6_se3_info["tcp_rotation_world"], dtype=np.float64
                )
                grasp_rot = np.asarray(
                    o6_se3_info["hand_rotation_world"], dtype=np.float64
                )
                grasp_pos = np.asarray(
                    o6_se3_info["tcp_position_world"], dtype=np.float64
                )
                cc_offset = np.asarray(
                    o6_se3_info["contact_center_offset_tcp"], dtype=np.float64
                )
            except Exception as exc:
                raise ValueError(f'O6 pose mapping failed: {exc}') from exc
            # Projection operates in the physical wrapper-hand frame.  The raw
            # calibrated pose is always attempted first.
            _orig_grasp_rot = grasp_rot.copy()
            if target_source == "result_candidate":
                report["result_source"] = str(result_path)
                report["candidate_index"] = idx
                report["result_pose_frame"] = str(result.get("pose_frame", "result"))
            approach_dir = None
            if approach_dirs is not None and idx < len(approach_dirs):
                approach_dir = approach_dirs[idx]
            # 两段式: ①自由规划到 pregrasp(目标-接近方向×5cm) ②Cartesian 沿接近方向到位
            approach_axis = np.asarray(grasp_frame_R[:, 0], dtype=np.float64)
            if approach_dir is not None:
                _ad = np.asarray(approach_dir, dtype=np.float64)
                if np.linalg.norm(_ad) > 1e-9:
                    approach_axis = _ad / np.linalg.norm(_ad)
            grasp_quat = quaternion_xyzw_from_wxyz(_quat_wxyz_from_matrix(grasp_R7))  # R7(link7/URDF TCP) 姿态
            pregrasp_pos = grasp_pos - approach_axis * args.pregrasp_offset_m  # 接近方向反向退 5cm
            report["grasp"] = {
                "source": target_source,
                "position": grasp_pos.tolist(),                      # TCP 规划目标(接触中心对准抓取点后)
                "contact_center_position": grasp_pos_cc.tolist(),    # 模型预测抓取点(物体夹持中心)
                "contact_center_offset_tcp": cc_offset.tolist() if cc_offset is not None else None,
                "pose_mapping": (
                    o6_se3_info["schema_version"] if o6_se3_info is not None
                    else "legacy-contact-center-offset"
                ),
                "pose_mapping_error": o6_se3_error,
                "tcp_to_grasp_rotation": (
                    o6_se3_info["tcp_to_grasp_rotation"].tolist()
                    if o6_se3_info is not None else None
                ),
                "pose_mapping_used_width_m": (
                    float(o6_se3_info["used_width_m"])
                    if o6_se3_info is not None else None
                ),
                "quat_xyzw": grasp_quat.tolist(),
                "approach_axis_world": approach_axis.tolist(),
                "pregrasp_position": pregrasp_pos.tolist(),
                "pregrasp_quat_xyzw": grasp_quat.tolist(),
                "candidate_index": idx,
                "motion_mode": "two_segment_pregrasp_approach",
            }
            report["target"] = {
                "source": f"{target_source}_pregrasp",
                "position": pregrasp_pos.tolist(),
                "quat_xyzw": grasp_quat.tolist(),
                "target_mode": "pregrasp",
            }
            target_pos = pregrasp_pos  # 首段目标 = pregrasp 位置
            target_quat = grasp_quat
        else:
            target_pos = current_pos + np.array([0.0, 0.0, float(args.relative_z)], dtype=np.float64)
            target_quat = current_quat.copy()
            report["target"] = {
                "source": target_source,
                "position": target_pos.tolist(),
                "quat_xyzw": target_quat.tolist(),
            }

        if args.result:
            safety_pos = grasp_pos  # 安全检查用最终抓取位置
            displacement = float(np.linalg.norm(safety_pos - current_pos))
        else:
            displacement = float(np.linalg.norm(target_pos - current_pos))
        if displacement > args.max_cartesian_step_m and not args.allow_large_motion:
            raise RuntimeError(
                f"target displacement {displacement:.3f}m exceeds --max-cartesian-step-m {args.max_cartesian_step_m:.3f}; "
                "use --allow-large-motion only after RViz inspection"
            )

        target_table = transform[:3, :3].T @ (target_pos - transform[:3, 3])
        table_half_size = table["dimensions"] * 0.5
        grasp_table = None
        grasp_in_table_footprint = None
        grasp_target_obstacles = None
        if args.result:
            grasp_table = transform[:3, :3].T @ (grasp_pos_cc - transform[:3, 3])  # 物体夹持中心(非TCP目标)判定所在障碍/桌面
            grasp_rel_table_box = grasp_table - table["center_table"]
            grasp_in_table_footprint = (
                abs(float(grasp_rel_table_box[0])) <= float(table_half_size[0])
                and abs(float(grasp_rel_table_box[1])) <= float(table_half_size[1])
            )
            grasp_target_obstacles = [
                box["id"]
                for box in obstacle_boxes
                if point_inside_box_table(grasp_table, box, extra_padding=args.position_tolerance_m)
            ]
        target_rel_table_box = target_table - table["center_table"]
        in_table_footprint = (
            abs(float(target_rel_table_box[0])) <= float(table_half_size[0])
            and abs(float(target_rel_table_box[1])) <= float(table_half_size[1])
        )
        if args.result:
            report["grasp"]["position_in_table_frame"] = grasp_table.tolist()
            report["grasp"]["grasp_position_in_table_frame"] = grasp_table.tolist()
            report["grasp"]["inside_table_footprint"] = bool(grasp_in_table_footprint)
            report["target"]["position_in_table_frame"] = target_table.tolist()
            report["target"]["inside_table_footprint"] = bool(in_table_footprint)
            report["grasp"]["inside_auto_obstacles"] = grasp_target_obstacles
            report["grasp"]["excluded_auto_obstacles"] = []
        else:
            report["target"]["position_in_table_frame"] = target_table.tolist()
            report["target"]["inside_table_footprint"] = bool(in_table_footprint)

        target_obstacles = [
            box["id"]
            for box in obstacle_boxes
            if point_inside_box_table(target_table, box, extra_padding=args.position_tolerance_m)
        ]
        if not args.result:
            report["target"]["inside_auto_obstacles"] = target_obstacles
        if target_obstacles and args.target_obstacle_policy == "fail" and args.two_stage:
            raise RuntimeError(
                "target is inside automatically detected obstacle collision object(s): "
                + ", ".join(target_obstacles)
                + "; inspect the point cloud, increase final/pregrasp offset, or choose another candidate"
            )
        if args.target_obstacle_policy == "exclude":
            # 排除判定含抓取点: IK-first 的终点手部与目标物必然相交(夹持=接触),
            # 不排除则 OMPL 拒绝碰撞终点(99999). 两段式同理(直线段终点与物体重合).
            obstacle_point_ids = set(target_obstacles)
            if args.result and grasp_target_obstacles:
                obstacle_point_ids |= set(grasp_target_obstacles)
            if obstacle_point_ids:
                active_obstacle_boxes = [box for box in obstacle_boxes if box["id"] not in obstacle_point_ids]
                report["target"]["excluded_auto_obstacles"] = sorted(obstacle_point_ids)
        else:
            report["target"]["excluded_auto_obstacles"] = []
            report["target"]["object_kept_in_scene"] = not args.two_stage
            # 注: 障碍物默认为逐簇凸包 mesh(obstacle_boxes_from_points geometry=mesh,
            # box_padding=0, 贴合点云表面); --obstacle-padding-m 仅影响凸包失败时的
            # 回退盒. 手部预闭合间隙(物体+3cm)由碰撞检查保证不接触物体.
        if in_table_footprint and float(target_table[2]) < float(args.min_table_clearance_m):
            raise RuntimeError(
                f"target table-frame z={target_table[2]:.3f} is below table clearance "
                f"{args.min_table_clearance_m:.3f} while inside calibrated table footprint"
            )

        emit_progress('collision_model')
        strict_checker = None
        if args.collision_policy == 'strict_grasp_v1':
            from strict_grasp_collision import (
                split_saved_target, StrictGraspChecker, CLEARANCE_M, CONTACT_DEPTH_M)
            validation = result.get('validation_context') or {}
            if validation.get('frame', 'table') not in ('table', 'result'):
                raise ValueError('strict grasp requires target points in saved table frame')
            target_table_points = _strict_target_table_points
            strict_target_world, strict_other_world = split_saved_target(
                points_table, target_table_points, transform, obstacle_boxes=obstacle_boxes)
            target_mesh = _strict_target_mesh
            # Target points were removed before obstacle clustering. Retain
            # every non-target body even when its mesh is near the grasp.
            merged_ids = set()
            active_obstacle_boxes.append({
                'id': 'strict_grasp_target', 'geometry_type': 'mesh',
                'mesh': target_mesh, 'pointcloud_world': strict_target_world})
            report['strict_scene'] = {
                'target_points': len(strict_target_world),
                'other_obstacle_points': len(strict_other_world),
                'merged_obstacle_ids_replaced': sorted(merged_ids),
                'target_excluded_before_clustering': True,
                'non_target_collision_objects': len(active_obstacle_boxes) - 1,
                'clearance_m': CLEARANCE_M, 'contact_depth_m': CONTACT_DEPTH_M,
                # 手部凸包穿透上限已取消(None): 主判定是点云表面距离, 臂部仍零容忍
                'hull_depth_limit_m': None, 'other_clearance_m': 0.0,
            }
            strict_checker = StrictGraspChecker(
                str(_O6_MJCF_PATH), strict_target_world, strict_other_world,
                collision_table)

        from planning_obstacle_preview import snapshot_obstacles
        report["planning_obstacle_geometry"] = snapshot_obstacles(active_obstacle_boxes)
        obstacle_objects, remove_strict_target = _planner_scene_objects(
            args, active_obstacle_boxes, report["planning_obstacle_geometry"],
            collision_table, strict_target_world if strict_checker is not None else None,
            grasp_pos, strict_checker)
        active_ids = {box["id"] for box in active_obstacle_boxes}
        remove_objects = [
            _make_remove_object(args.base_frame, f"auto_obstacle_{index:03d}")
            for index in range(int(obstacle_max_count))
            if f"auto_obstacle_{index:03d}" not in active_ids
        ]
        if remove_strict_target:
            remove_objects.append(_make_remove_object(args.base_frame, 'strict_grasp_target'))
            report['strict_target_scene_policy'] = 'raw_points_checked_by_strict_validator'
        # O6 手碰撞体: attached mesh(真实手形, 挂 link7 跟臂运动), 预闭合手姿随候选变化
        if not o6_ps:
            if args.result:
                raise RuntimeError("candidate O6 preshape unavailable; refusing handless planning")
            o6_ps = dict(_O6_PRESHAPE_FALLBACK)
        o6_attached = _o6_attached_collision_object(o6_ps)
        args._o6_attached = o6_attached

        # GPU collision: analytic solid tabletop + raw object point clouds.
        # A sampled tabletop cannot detect a finger after it crosses the plane.
        gpu_checker = None
        report["gpu_collision"] = {"available": False, "reason": "CUDA unavailable; shared MoveIt mesh validation remains active"}
        _gpu_all_obstacles = []      # 全部点云障碍(含目标簇)
        _gpu_target_obstacles = []   # 仅目标簇(用于记录终点接触深度)
        _gpu_non_target_obstacles = []  # 排除目标簇(贴合段判定用)
        _exempt_obstacle_ids = []    # ACM/GPU 分段语义豁免的目标簇 id
        _target_envelope = None      # 目标局部包络(凸包穿透模型)
        _gpu_target_rest = []        # 目标簇包络外点(路径段严格检查用)
        _target_limit = (float(args.target_penetration_limit_m)
                         if args.allow_hand_object_contact else 0.0)
        try:
            from gpu_pointcloud_checker import GpuPointcloudChecker, TORCH_AVAILABLE
            if TORCH_AVAILABLE and strict_checker is None:
                gpu_checker = GpuPointcloudChecker(
                    str(_O6_MJCF_PATH),
                    contact_threshold_m=args.gpu_contact_threshold_m,
                )
                gpu_checker.set_table_geometry("calibrated_table", collision_table)
                # 目标簇集合 = 与 exclude 策略同口径(TCP 目标 + 夹持中心所在簇)
                _exempt_candidates = set(target_obstacles) | set(grasp_target_obstacles or [])
                for box in active_obstacle_boxes:
                    pc = box.get("pointcloud_world")
                    if pc is not None and len(pc) > 3:
                        _gpu_all_obstacles.append({"id": box["id"], "points": pc})
                        if box["id"] in _exempt_candidates:
                            _gpu_target_obstacles.append({"id": box["id"], "points": pc})
                        else:
                            _gpu_non_target_obstacles.append({"id": box["id"], "points": pc})
                gpu_checker.set_obstacles_from_pointclouds(_gpu_all_obstacles)
                # 目标局部包络(2026-09-19 规则): 抓取中心邻域内目标簇点的凸包。
                # 手部豁免从"整个目标簇"收缩为"进入局部包络 <= limit";
                # 包络外的目标簇其余点仅路径段恢复严格(见轨迹检查处)。
                _target_rule = {"mode": "none", "reason": "no target cluster"}
                if _gpu_target_obstacles:
                    from target_penetration import (  # noqa: PLC0415
                        LocalEnvelopeModel, split_envelope_rest)
                    _tgt_pts = np.vstack([o["points"] for o in _gpu_target_obstacles])
                    _target_envelope = LocalEnvelopeModel(
                        _tgt_pts, grasp_pos_cc,
                        radius_m=float(args.target_envelope_radius_m))
                    _env_pts, _rest_pts = split_envelope_rest(
                        _tgt_pts, grasp_pos_cc,
                        radius_m=float(args.target_envelope_radius_m))
                    if len(_rest_pts) > 3:
                        _gpu_target_rest = [{"id": "target_cluster_rest",
                                             "points": _rest_pts}]
                    _target_rule = {
                        "mode": "local_envelope_penetration",
                        "envelope_radius_m": float(args.target_envelope_radius_m),
                        "limit_m": _target_limit,
                        "envelope_points": int(len(_env_pts)),
                        "cluster_points": int(len(_tgt_pts)),
                        "cluster_rest_points": int(len(_rest_pts)),
                    }
                report["gpu_collision"] = {
                    "available": True,
                    "mode": "shared_pointcloud_table_mesh+supplemental_pointcloud",
                    "table_collision_mode": "pointcloud_table_prism_v1",
                    "contact_threshold_m": float(args.gpu_contact_threshold_m),
                    "hand_mesh_links": len(gpu_checker.hand_data),
                    "target_contact_policy": args.target_obstacle_policy,
                    "target_rule": _target_rule,
                    "table_analytic": collision_table,
                    "obstacles": len(_gpu_all_obstacles) + 1,
                    "obstacle_ids": ["calibrated_table"] + [o["id"] for o in _gpu_all_obstacles]}
        except Exception as gpu_exc:
            report["gpu_collision"] = {"available": False, "error": str(gpu_exc)[:100]}
        if strict_checker is not None:
            report["gpu_collision"] = {
                "available": True,
                "mode": "strict_saved_target_mesh_and_scene_points",
                "table_collision_mode": "pointcloud_table_prism_v1",
                "contact_threshold_m": CLEARANCE_M,
                "target_contact_policy": "transit_strict_carry_hand_only",
                "target_rule": {"mode": "strict_grasp_v1", "clearance_m": CLEARANCE_M,
                                "contact_depth_m": CONTACT_DEPTH_M,
                                "hull_depth_limit_m": None,
                                "other_clearance_m": 0.0,
                                "closing_collision_check": ("moveit_mesh_sweep_target_hand_allowed"
                                    if _POST_GRASP_COLLISION_CHECKS_ENABLED else "disabled"),
                                "lift_target_motion": "static"},
                "hand_mesh_links": 12, "arm_mesh_links": 7,
            }

        # 场景应用(桌面+障碍物: OMPL 用于路径避障)
        scene_objects = [table_object] + obstacle_objects
        scene_diff_objects = remove_objects + scene_objects
        report["scene_collision_object_ids"] = [obj.id for obj in scene_objects]
        report["scene_removed_collision_object_ids"] = [obj.id for obj in remove_objects]
        if not args.no_apply_scene:
            # 清理遗留的手部凸包(world+attached 双通道): 它曾被误放进 world 通道,
            # 成为与 link7 永久相交的固定障碍 → 所有轨迹 INVALID_MOTION_PLAN(-2)
            _hand_purge = [_make_remove_object(args.base_frame, "o6_hand_collision")]
            _attached_removals = [_make_detach_attached_object("o6_hand_collision")]
            # 项目 MoveIt 启动入口已移除原装右侧夹爪几何；此处只提供
            # 候选实际手姿的 O6 URDF 几何，不用 ACM 改写掩盖旧碰撞体。
            report["planning_scene_transport"] = _apply_planning_scene_with_fallback(
                node, scene_diff_objects + _hand_purge, args,
                attached_removals=_attached_removals)
            _apply_attached_collision_object(node, o6_attached, args)
            report["o6_collision_model"] = "shared_attached_12_link_meshes"
            report["o6_collision_mesh_count"] = len(o6_attached.object.meshes)
            report["planning_scene_applied"] = True
            if strict_checker is not None:
                _exempt_obstacle_ids = _set_strict_hand_contact_phase(
                    node, args, active_obstacle_boxes, 'transit')
                report['hand_object_contact'] = {
                    'policy': 'strict_grasp_v1',
                    'planning_target_hand_collision': 'enforced_by_moveit',
                    'non_target_hand_collision': ('enforced_by_moveit_all_phases'
                        if _POST_GRASP_COLLISION_CHECKS_ENABLED else 'enforced_before_closing'),
                    'planning_exempted_obstacle_ids': [],
                    'exempted_obstacle_ids': [],
                    'target_contact_phases': ['final_insert', 'closing', 'carry'],
                }
            # ACM 豁免 手×目标簇(夹持=受控接触): 让 IK 终点在 MoveIt/OMPL 侧合法。
            # 全量 merge 实现(见函数 docstring), 规划结束后在 finally 恢复。
            # 穿体风险由 GPU 目标局部包络穿透限制兜底(手进入包络 <= limit)。
            if args.allow_hand_object_contact and args.result and strict_checker is None:
                _exempt_obstacle_ids = sorted(
                    set(target_obstacles) | set(grasp_target_obstacles or []))
                if _exempt_obstacle_ids:
                    _allow_hand_object_contact(node, _exempt_obstacle_ids, args, allowed=True)
                    report["hand_object_contact"] = {
                        "policy": "local_envelope_penetration",
                        "exempted_obstacle_ids": _exempt_obstacle_ids,
                        "envelope_radius_m": float(args.target_envelope_radius_m),
                        "penetration_limit_m": _target_limit,
                        "approach_radius_m": float(args.pregrasp_offset_m),
                    }
        else:
            report["planning_scene_applied"] = False
            report["planning_scene_transport"] = {"transport": "disabled"}
            raise RuntimeError("candidate planning requires applying the shared collision scene")

        if not args.via_route_plan:
            emit_progress('start_collision')
            report["moveit_start_check"] = _check_moveit_states(node, args,
                [[start_joint_state[name] for name in RIGHT_ARM_JOINTS]])
            if not report["moveit_start_check"]["valid"]:
                report["failure_stage"] = "start_collision"
                raise RuntimeError("start state invalid with complete O6 hand and solid table")

        # ===== via 中间位置段: 先依次精确到达用户指定关节位形, 再做抓取规划 =====
        # 每段 OMPL 规划到精确关节目标(与 pregrasp 段同机制), 重定时后前置进
        # 组合轨迹; pregrasp 及后续段起点=最后 via 终点。合并进同一份轨迹意味着
        # MuJoCo 预览/仿真/真机执行天然一致。report["start_joint_state"] 保持
        # 物理起始(执行起点一致性门禁依赖轨迹首点=当前关节)。
        via_waypoints = _parse_via_joints(args.via_joints)
        via_prefix_points = []
        via_last_time = 0.0
        via_last_positions = None
        via_segments = {}
        if args.via_route_plan and via_waypoints:
            raise ValueError("--via-route-plan and --via-joints are mutually exclusive")
        if args.via_route_plan:
            # Reuse the fixed route exactly. Its scene and physical start are
            # operator controlled; only check file integrity and continuity.
            _route = _saved_route
            _trajectory = _route["trajectory"]
            _points = _trajectory["points"]
            if _trajectory.get("joint_names") != RIGHT_ARM_JOINTS or len(_points) < 2:
                raise ValueError("saved route trajectory is invalid")
            _times = [float(p["time_from_start_s"]) for p in _points]
            if _times[0] != 0 or any(b < a for a, b in zip(_times, _times[1:])):
                raise ValueError("saved route trajectory time is invalid")
            _positions = [p["positions"] for p in _points]
            if any(len(q) != 7 or not np.isfinite(np.asarray(q, dtype=float)).all()
                   for q in _positions):
                raise ValueError("saved route trajectory positions are invalid")
            _waypoints = _route["waypoints"]
            if not _waypoints or np.max(np.abs(np.asarray(_positions[0]) -
                                           np.asarray(_route["start_joints"]))) > .02:
                raise ValueError("saved route first point is invalid")
            if np.max(np.abs(np.asarray(_positions[-1]) -
                              np.asarray(_waypoints[-1]["joints"]))) > .02:
                raise ValueError("saved route endpoint is invalid")
            _source_start_check = _route.get("source_start_check") or {}
            if _source_start_check.get("valid") is not True:
                raise ValueError("saved route lacks a successful original start check")
            report["moveit_start_check"] = {
                **_source_start_check, "reused_from_saved_route": True}
            report["via_waypoints"] = _waypoints
            report["via_route_id"] = _route["id"]
            report["via_route_reused"] = True
            _route_check = _check_moveit_path(node, args, _positions)
            report['via_route_mesh_check'] = _route_check
            if not _route_check['valid']:
                report['failure_stage'] = 'via_route_collision'
                raise RuntimeError('saved route collides with current hand/scene meshes')
            via_prefix_points = list(_points)
            via_last_time = float(_times[-1])
            via_last_positions = np.asarray(_positions[-1], dtype=np.float64)
            via_segments = _route["segments"]
            report["via_segments"] = via_segments
            start_joint_state = dict(zip(RIGHT_ARM_JOINTS, _waypoints[-1]["joints"]))
        elif via_waypoints:
            report["via_waypoints"] = [
                {"name": w["name"], "joints": w["joints"]} for w in via_waypoints]
            _via_current = dict(start_joint_state)
            for _vi, _vw in enumerate(via_waypoints):
                emit_progress('via_planning', waypoint=_vi + 1)
                _vjoints = _vw["joints"]
                _vlabel = _vw["name"] or f"via_{_vi + 1}"
                _vcheck = _check_moveit_states(node, args, [_vjoints])
                report.setdefault("via_checks", []).append(
                    {"name": _vlabel, "check": _vcheck})
                if not _vcheck["valid"]:
                    report["failure_stage"] = f"via_{_vi}_collision"
                    report["ok"] = False
                    raise RuntimeError(
                        f"via waypoint '{_vlabel}': goal state invalid in shared "
                        f"MoveIt/O6 collision scene")
                if strict_checker is not None:
                    # strict: via 目标位形本身也须独立几何校验(transit 相位)
                    _vg = strict_checker.check(_vjoints, o6_ps, phase="transit")
                    if not _vg["collision_free"]:
                        report["failure_stage"] = f"via_{_vi}_strict_collision"
                        report["ok"] = False
                        raise RuntimeError(
                            f"via waypoint '{_vlabel}': strict goal collision: "
                            f"{_vg['violations'][:2]}")
                _vgoal = _move_group_to_joints(
                    node, args, _vjoints, _via_current,
                    collision_objects=scene_diff_objects, plan_only=True,
                    planning_phase="transit",
                )
                if not _vgoal.get("success"):
                    report["failure_stage"] = f"via_{_vi}_path_failed"
                    report["ok"] = False
                    raise RuntimeError(
                        f"via waypoint '{_vlabel}': OMPL to exact joints failed "
                        f"(error {_vgoal.get('error_code')})")
                _vpts = _trajectory_points_retimed(
                    (_vgoal.get("trajectory") or {}).get("points"),
                    start_time_s=via_last_time,
                    reference_positions=via_last_positions,
                )
                if _vpts:
                    # 与 pregrasp 段同口径: MoveIt 逐点状态校验(同一 FCL 场景)
                    _vtraj_check = _check_moveit_path(
                        node, args, [p["positions"] for p in _vpts])
                    report.setdefault("via_trajectory_checks", []).append(
                        {"name": _vlabel, "check": _vtraj_check})
                    if not _vtraj_check["valid"]:
                        report["failure_stage"] = f"via_{_vi}_path_collision"
                        report["ok"] = False
                        raise RuntimeError(
                            f"via waypoint '{_vlabel}': trajectory invalid in shared "
                            f"MoveIt/O6 collision scene")
                if strict_checker is not None and _vpts and not args.manual_collision_review:
                    # strict: via 段同属 transit 相位, 独立几何检查(自适应细分,
                    # 无任何目标豁免) — 与 pregrasp 段同口径
                    _vstrict = strict_checker.check_path(
                        [p["positions"] for p in _vpts], o6_ps, phase="transit")
                    report.setdefault("via_strict_checks", []).append(
                        {"name": _vlabel, "check": _vstrict})
                    if not _vstrict["collision_free"]:
                        report["failure_stage"] = f"via_{_vi}_strict_collision"
                        report["ok"] = False
                        raise RuntimeError(
                            f"via waypoint '{_vlabel}': strict transit collision at "
                            f"waypoint {_vstrict.get('trajectory_index')}: "
                            f"{_vstrict.get('violations')}")
                elif gpu_checker is not None and _vpts:
                    from target_penetration import (  # noqa: PLC0415
                        check_trajectory_with_target_limit)
                    # 与主轨迹路径段同口径: 非目标+包络外目标簇点严格 + 包络穿透限制
                    gpu_checker.set_obstacles_from_pointclouds(
                        _gpu_non_target_obstacles + _gpu_target_rest)
                    _vgpu = check_trajectory_with_target_limit(
                        gpu_checker, [p["positions"] for p in _vpts],
                        o6_ps or {}, _target_envelope, _target_limit)
                    _vncol = sum(1 for r in _vgpu if not r["collision_free"])
                    if _vncol > 0:
                        report["failure_stage"] = f"via_{_vi}_gpu_collision"
                        report["ok"] = False
                        raise RuntimeError(
                            f"via waypoint '{_vlabel}': GPU real-mesh trajectory "
                            f"collision at {_vncol} points")
                _vt0 = via_last_time
                via_prefix_points.extend(_vpts)
                if _vpts:
                    via_last_time = float(_vpts[-1]["time_from_start_s"])
                    via_last_positions = np.asarray(_vpts[-1]["positions"], dtype=np.float64)
                _vseg = dict(_vgoal)
                _vseg["name"] = _vlabel
                _vseg["joints"] = list(_vjoints)
                _vseg["t_start_s"] = _vt0
                _vseg["t_end_s"] = via_last_time
                via_segments[f"via_{_vi}"] = _vseg
                _via_current = dict(zip(RIGHT_ARM_JOINTS, _vjoints))
            report["via_segments"] = via_segments
            # pregrasp 及后续段从最后 via 出发
            start_joint_state = _via_current

        if args.result:
            # ===== IK-first 规划(默认): 先求精确关节角, 再 OMPL 到关节角目标 =====
            # 流程: ① IK 反解精确抓取位姿(Home 种子, 预筛已验证可达)
            #       ② OMPL 规划从当前关节到精确关节角(关节约束, 碰撞检查)
            #       → 终点 = IK 解, 无需后续精修
            # 回退: IK 失败 → 旧方案(OMPL 位姿容差球 + 精修链)
            stage1_target = grasp_pos if not args.two_stage else pregrasp_pos
            report["planning"]["strategy"] = (
                "ik_first_to_grasp" if not args.two_stage else "pregrasp_plus_final_approach")

            if not args.two_stage:
                target_pos=grasp_pos;target_quat=grasp_quat
                report['target'].update(source='result_candidate_tcp',target_mode='grasp',
                    position=grasp_pos.tolist(),quat_xyzw=grasp_quat.tolist(),
                    position_in_table_frame=(transform[:3,:3].T@(grasp_pos-transform[:3,3])).tolist())
                report['grasp']['final_approach_position']=grasp_pos.tolist()
                report['grasp']['final_approach_quat_xyzw']=grasp_quat.tolist()
                # ① IK 精确反解 — 先试原始角度, 失败后才投影
                # IK 目标用 R7 = R_vlg @ R70⁻¹(link7/URDF TCP 系), 与 /compute_ik 同口径;
                # FK 样本只提供种子；无近邻仍调用 IK，不能据此判不可达
                _ik_home_seed = dict(zip(RIGHT_ARM_JOINTS, [0.0, 0.5, 0.0, 1.0, 0.0, 0.3, 0.0]))

                emit_progress('solving_ik')
                q_target = None if args.projection_only else _solve_hand_pose_fast(node,args,grasp_pos_cc,_orig_grasp_rot,cc_offset)
                report['orientation_projection']={'applied':False,'reason':'original_pose'}
                report['ik_first_result']={'success':q_target is not None,'mode':'original_angle'}
                if q_target is None and not args.no_orientation_projection and args.projection_mode=='constrained':
                    emit_progress('projecting_pose')
                    cs=_project_and_solve_constrained(node,args,grasp_pos_cc,_orig_grasp_rot,_gt_int,cc_offset,width_m=_wv)
                    if cs is not None:
                        q_target=cs['q'];grasp_rot=cs['R_hand'];grasp_R7=_hand_to_link7_rotation(grasp_rot)
                        grasp_pos=grasp_pos_cc-grasp_R7@cc_offset
                        grasp_frame_R=grasp_R7@o6_se3_info['tcp_to_grasp_rotation']
                        approach_axis=grasp_frame_R[:,0]
                        grasp_quat=quaternion_xyzw_from_wxyz(_quat_wxyz_from_matrix(grasp_R7))
                        pregrasp_pos=grasp_pos-approach_axis*float(args.pregrasp_offset_m)
                        report['orientation_projection']={'applied':True,'deviation_deg':cs['deviation_deg'],
                            'closing_constraint_satisfied':True,'closing_elevations_deg':cs['closing_elevations_deg'],
                            'projected_ap_z':cs['ap_z'],'parent_candidate_index':idx}
                        report['grasp'].update(position=grasp_pos.tolist(),quat_xyzw=list(grasp_quat),
                            approach_axis_world=approach_axis.tolist(),pregrasp_position=pregrasp_pos.tolist(),
                            pregrasp_quat_xyzw=list(grasp_quat),final_approach_position=grasp_pos.tolist(),
                            final_approach_quat_xyzw=list(grasp_quat),parent_candidate_index=idx,
                            original_tcp_position=o6_se3_info['tcp_position_world'].tolist(),
                            original_tcp_rotation=o6_se3_info['tcp_rotation_world'].tolist())
                        target_pos=grasp_pos;target_quat=grasp_quat
                        report['target'].update(position=grasp_pos.tolist(),quat_xyzw=list(grasp_quat),
                            position_in_table_frame=(transform[:3,:3].T@(grasp_pos-transform[:3,3])).tolist())
                        report['ik_first_result']={'success':True,'mode':'projected_constrained'}
                        from o6_mapping.projection import revalidate
                        scene=points_table@transform[:3,:3].T+transform[:3,3]
                        validation=result.get('validation_context') or {}
                        obj=np.asarray(validation.get('object_points',[]),dtype=float).reshape(-1,3)
                        camera=np.asarray(validation.get('camera_center',[0,0,0]),dtype=float)
                        if validation.get('frame','table') in ('table','result'):
                            obj=obj@transform[:3,:3].T+transform[:3,3];camera=transform[:3,:3]@camera+transform[:3,3]
                        check=revalidate(grasp_pos_cc,grasp_R7,_wv,_gt_int,scene,obj,camera)
                        report['projected_geometry_check']=check
                        if not check['passed']:
                            report['failure_stage']='grasp_geometry_failed' if check.get('reason')=='projected_approach_collision' else 'system_error'
                            raise RuntimeError('projected geometry validation failed: '+str(check))
                if q_target is None:
                    report['failure_stage']='ik_failed'
                    raise RuntimeError('IK-first: no exact solution within permitted pose policy')
                if strict_checker is not None:
                    # The network target may put an open palm inside the object.
                    # Find the nearest collision-free wrist pose before closing.
                    # 每个撤退 trial 同时按 final_insert 口径复查: 手部允许接触目标
                    # (凸包穿透不设上限), 为后续"前插收尾段"选出最深贴靠终点。
                    emit_progress('goal_collision')
                    _strict_retreat_checks = []
                    report['strict_goal_search'] = _strict_retreat_checks
                    _original_grasp_pos = np.asarray(grasp_pos, dtype=float).copy()
                    _strict_q, _retreat_m, _strict_insert_target = _search_strict_grasp_goal(
                        node, args, strict_checker, q_target, _original_grasp_pos,
                        grasp_pos_cc, approach_axis, grasp_rot, cc_offset, o6_ps,
                        _strict_retreat_checks, active_obstacle_boxes=active_obstacle_boxes)
                    if _strict_q is None:
                        report['failure_stage'] = 'strict_goal_collision'
                        raise RuntimeError('no collision-free open-hand grasp pose within 8 cm retreat')
                    q_target = _strict_q
                    grasp_pos = _original_grasp_pos - approach_axis * _retreat_m
                    report['grasp']['strict_retreat_m'] = float(_retreat_m)
                    report['grasp']['position'] = grasp_pos.tolist()
                    report['grasp']['final_approach_position'] = grasp_pos.tolist()
                    report['target']['position'] = grasp_pos.tolist()
                    # 前插收尾段参数: 撤退终点(轨迹终点) → final_insert 允许的最深
                    # 贴靠位。insert_m < 2mm 视为无需前插(贴靠位≈撤退位)。
                    _strict_insert = {'insert_m': 0.0, 'target_retreat_m': float(_retreat_m)}
                    if _strict_insert_target is not None:
                        _ins_retreat_m, _ins_q, _ins_pos = _strict_insert_target
                        _ins_m = float(_retreat_m) - float(_ins_retreat_m)
                        if _ins_m >= 0.002:
                            _strict_insert = {'insert_m': _ins_m,
                                              'target_retreat_m': float(_ins_retreat_m),
                                              'target_position': np.asarray(_ins_pos, dtype=float),
                                              'target_joints': _ins_q}
                    report['strict_insert_search'] = {
                        'trials': [{k: v for k, v in c.items()} for c in _strict_retreat_checks],
                        'insert_m': _strict_insert['insert_m'],
                        'target_retreat_m': _strict_insert['target_retreat_m'],
                    }
                report['ik_first_result']['joints']=list(map(float,q_target))
                # Verify the returned solution against the exact normalized TCP.
                import mujoco
                _model,_data=_o6_mj_model()
                for _name,_value in zip(RIGHT_ARM_JOINTS,q_target):
                    _jid=mujoco.mj_name2id(_model,mujoco.mjtObj.mjOBJ_JOINT,_name)
                    _data.qpos[_model.jnt_qposadr[_jid]]=float(_value)
                mujoco.mj_forward(_model,_data)
                _bid=mujoco.mj_name2id(_model,mujoco.mjtObj.mjOBJ_BODY,'openarm_right_link7')
                _rotation=_data.xmat[_bid].reshape(3,3)
                _position=_data.xpos[_bid]+_rotation@link7_to_tcp()
                _position_error=float(np.linalg.norm(_position-grasp_pos))
                _angle_error=float(np.arccos(np.clip((np.trace(_rotation.T@grasp_R7)-1)/2,-1,1)))
                report['ik_fk_validation']={'position_error_m':_position_error,'rotation_error_rad':_angle_error,
                    'position_tolerance_m':.001,'rotation_tolerance_rad':.01}
                if _position_error>.001 or _angle_error>.01:
                    report['failure_stage']='ik_failed'
                    raise RuntimeError('IK solution does not match normalized TCP target')

                # ①.5 GPU 验证 IK 终点(真实 mesh + 桌面/非目标障碍物) — 目标局部包络规则:
                #     判定 = 非目标严格 + 手进入目标局部包络穿透 <= limit;
                #     同时用仅目标簇集合复检一次, 把终点接触深度记入报告供审计。
                if strict_checker is not None:
                    _strict_goal = strict_checker.check(q_target, o6_ps, phase='approach')
                    report['gpu_goal_check'] = _strict_goal
                    if not _strict_goal['collision_free']:
                        report['failure_stage'] = 'strict_goal_collision'
                        raise RuntimeError(f"strict grasp goal collision: {_strict_goal['violations'][:2]}")
                elif gpu_checker is not None:
                    _gpu_hand = o6_ps or {}
                    if _exempt_obstacle_ids and _gpu_target_obstacles:
                        gpu_checker.set_obstacles_from_pointclouds(_gpu_target_obstacles)
                        _tc = gpu_checker.check_state(np.array(q_target), _gpu_hand)
                        _tc_contact = {}
                        for _oid, _c in (_tc.get("nearest_contacts") or {}).items():
                            if _c.get("distance_m") is not None and _c["distance_m"] <= 0.0031:
                                _tc_contact = {
                                    "id": _oid, "hand_link": _c.get("hand_link"),
                                    "distance_m": _c.get("distance_m"),
                                    "hand_point_world": _c.get("hand_point_world"),
                                }
                        report.setdefault("hand_object_contact", {})[
                            "goal_target_contact"] = _tc_contact or None
                    from target_penetration import check_state_with_target_limit  # noqa: PLC0415
                    gpu_checker.set_obstacles_from_pointclouds(_gpu_non_target_obstacles)
                    _gpu_result = check_state_with_target_limit(
                        gpu_checker, np.array(q_target), _gpu_hand,
                        _target_envelope, _target_limit)
                    gpu_checker.set_obstacles_from_pointclouds(_gpu_all_obstacles)
                    _gpu_result["hand_shape_stage"] = "preopen"
                    report["gpu_goal_check"] = _gpu_result
                    if not _gpu_result["collision_free"]:
                        report["failure_stage"]="goal_collision"
                        report["ok"] = False
                        raise RuntimeError(
                            f"IK-first: GPU real-mesh collision at goal: {_gpu_result['colliding']}")

                report["moveit_goal_check"] = _check_moveit_states(node, args, [q_target])
                if not report["moveit_goal_check"]["valid"]:
                    report["failure_stage"] = "goal_collision"
                    raise RuntimeError("goal invalid in shared MoveIt/O6 collision scene")
                # OMPL always searches with the full candidate hand attached.
                _ompl_collision = scene_diff_objects
                # GPU 擦碰回喂: 路径段碰撞时把碰点做成临时球体并入下一轮 OMPL
                # 的 scene_diff(引导绕行), 而非直接判死候选。retries=0 与旧行为一致。
                _gpu_feedback = _planner_gpu_feedback(args)
                _feedback_objects = []
                for _attempt in range(_gpu_feedback["max_retries"] + 1):
                    emit_progress('path_planning', attempt=_attempt + 1)
                    pregrasp_goal = _move_group_to_joints(
                        node, args, q_target, start_joint_state,
                        collision_objects=_ompl_collision + _feedback_objects, plan_only=True,
                    )
                    report["pregrasp_result"] = pregrasp_goal
                    report["pregrasp_result"]["mode"] = args.planner + "_to_joints"
                    if not pregrasp_goal["success"]:
                        report["failure_stage"]="path_failed"
                        report["ok"] = False
                        raise RuntimeError(
                            f"IK-first: {args.planner} to exact joints failed (error {pregrasp_goal.get('error_code')})")

                    report["moveit_trajectory_check"] = _check_moveit_path(node, args,
                        [p["positions"] for p in pregrasp_goal["trajectory"]["points"]])
                    if not report["moveit_trajectory_check"]["valid"]:
                        report["failure_stage"] = "path_collision"
                        raise RuntimeError("trajectory invalid in shared MoveIt/O6 collision scene")

                    if args.manual_collision_review and strict_checker is not None:
                        report["gpu_trajectory_check"] = {
                            "skipped": True, "collision_free": None,
                            "reason": "operator_reviews_full_grasp_path",
                        }
                        break

                    # ②.5 GPU 验证整条轨迹(真实 mesh) — 目标局部包络规则:
                    #     全段: 非目标障碍/桌面 3mm 严格 + 手进入目标局部包络穿透 <= limit;
                    #     路径段(TCP 距抓取点 > pregrasp-offset)另查目标簇包络外点
                    #       (严格 3mm, 拦截横穿大簇其余部分的路径);
                    #     贴合段对包络外点维持豁免(实验: 恢复严格会误杀贴近场景的抓取)。
                    emit_progress('path_collision')
                    if gpu_checker is None and strict_checker is None:
                        break
                    _traj_pts = (pregrasp_goal.get("trajectory") or {}).get("points") or []
                    if not _traj_pts:
                        break
                    _traj_joints = [p["positions"] for p in _traj_pts]
                    if strict_checker is not None:
                        # 分段检查(报告诊断用): 路径段/贴合段对 other 均为"贴近不算碰,
                        # 表面点重合才算"(omnirobovlg 口径, 实测 3mm 净距对贴近场景
                        # 9 例误杀 — 大簇含工作区结构与融合残影, 且被剔除出 OMPL
                        # 场景后规划器无从避让); 非目标真实障碍由 MoveIt FCL 兜底。
                        _approach_mask = _approach_segment_mask(
                            _traj_joints, grasp_pos, args.pregrasp_offset_m)
                        _path_joints = [q for q, m in zip(_traj_joints, _approach_mask) if not m]
                        _appr_joints = [q for q, m in zip(_traj_joints, _approach_mask) if m]
                        _strict_path = (strict_checker.check_path(_path_joints, o6_ps, phase='transit')
                                        if _path_joints else
                                        {"collision_free": True, "checked": 0, "phase": "transit"})
                        _strict_appr = (strict_checker.check_path(_appr_joints, o6_ps, phase='approach')
                                        if _appr_joints else
                                        {"collision_free": True, "checked": 0, "phase": "approach"})
                        report['gpu_trajectory_check'] = {
                            "path": _strict_path, "approach": _strict_appr,
                            "collision_free": (_strict_path["collision_free"]
                                               and _strict_appr["collision_free"]),
                            "checked": _strict_path.get("checked", 0) + _strict_appr.get("checked", 0),
                        }
                        if not report['gpu_trajectory_check']['collision_free']:
                            report['failure_stage'] = 'strict_path_collision'
                            _bad = (_strict_path if not _strict_path["collision_free"]
                                    else _strict_appr)
                            report['gpu_trajectory_check'].update(_bad)
                            raise RuntimeError(
                                f"strict grasp {_bad.get('phase', 'transit')} collision at waypoint "
                                f"{_bad.get('trajectory_index')}: "
                                f"{_bad.get('violations', [])[:2]}")
                        break
                    _approach_mask = _approach_segment_mask(
                        _traj_joints, grasp_pos, args.pregrasp_offset_m)
                    _path_joints = [q for q, m in zip(_traj_joints, _approach_mask) if not m]
                    _appr_joints = [q for q, m in zip(_traj_joints, _approach_mask) if m]
                    _seg_reports = {}
                    _n_col = 0
                    _first_col_payload = None
                    _path_results = None
                    from target_penetration import (  # noqa: PLC0415
                        check_trajectory_with_target_limit)
                    if _path_joints:
                        gpu_checker.set_obstacles_from_pointclouds(
                            _gpu_non_target_obstacles + _gpu_target_rest)
                        _r = check_trajectory_with_target_limit(
                            gpu_checker, _path_joints, o6_ps or {},
                            _target_envelope, _target_limit)
                        _path_results = _r
                        _c = sum(1 for r in _r if not r["collision_free"])
                        _seg_reports["path"] = {
                            "checked": len(_r), "collisions": _c,
                            "collision_free": _c == 0,
                            "target_rule": "local_envelope_penetration",
                            "target_cluster_rest_checked": bool(_gpu_target_rest)}
                        _n_col += _c
                        if _c and _first_col_payload is None:
                            _fi = next(i for i, r in enumerate(_r) if not r["collision_free"])
                            _first_col_payload = {
                                "segment": "path", "trajectory_index": _fi, **_r[_fi]}
                    if _appr_joints:
                        gpu_checker.set_obstacles_from_pointclouds(_gpu_non_target_obstacles)
                        _r = check_trajectory_with_target_limit(
                            gpu_checker, _appr_joints, o6_ps or {},
                            _target_envelope, _target_limit)
                        _c = sum(1 for r in _r if not r["collision_free"])
                        _seg_reports["approach"] = {
                            "checked": len(_r), "collisions": _c,
                            "collision_free": _c == 0,
                            "target_rule": "local_envelope_penetration",
                            "target_cluster_rest_exempted": True}
                        _n_col += _c
                        if _c and _first_col_payload is None:
                            _fi = next(i for i, r in enumerate(_r) if not r["collision_free"])
                            _first_col_payload = {
                                "segment": "approach", "trajectory_index": _fi, **_r[_fi]}
                    report["gpu_trajectory_check"] = {
                        "checked": len(_traj_joints), "collisions": _n_col,
                        "collision_free": _n_col == 0,
                        "segments": _seg_reports,
                        "hand_shape_stage": "preopen",
                    }
                    if _n_col == 0:
                        if _attempt:
                            _gpu_feedback["succeeded_after_attempts"] = _attempt
                        break
                    report["gpu_trajectory_check"]["first_collision"] = _first_col_payload
                    _attempt_record = {
                        "attempt": _attempt,
                        "path_collisions": _seg_reports.get("path", {}).get("collisions", 0),
                        "approach_collisions": _seg_reports.get("approach", {}).get("collisions", 0),
                        "first_collision": _first_col_payload,
                    }
                    if _attempt >= _gpu_feedback["max_retries"] or not _path_results:
                        # 重试额度耗尽或无法提取路径段碰点: 维持旧判死语义
                        _gpu_feedback["attempts"].append(_attempt_record)
                        report["gpu_feedback"] = _gpu_feedback
                        report["failure_stage"]="path_collision"
                        report["ok"] = False
                        raise RuntimeError(
                            f"IK-first: GPU trajectory collision "
                            f"(segment {_first_col_payload.get('segment')}, "
                            f"index {_first_col_payload.get('trajectory_index')}): "
                            f"{_first_col_payload.get('colliding')}")
                    _spheres = _gpu_feedback_spheres(
                        _path_results, grasp_pos,
                        keepout_m=float(args.pregrasp_offset_m),
                        radius_m=_gpu_feedback["sphere_radius_m"],
                        base_frame=args.base_frame, attempt=_attempt)
                    _attempt_record["spheres_added"] = len(_spheres)
                    _gpu_feedback["attempts"].append(_attempt_record)
                    if not _spheres:
                        # 碰点全在贴合段领地内: 不加球, 纯重掷(OMPL 随机性)再试
                        continue
                    _feedback_objects += _spheres
                    _gpu_feedback["spheres_added"] += len(_spheres)
                report["gpu_feedback"] = _gpu_feedback
            else:
                pregrasp_goal = _move_group_trajectory(
                    node, args, stage1_target, grasp_quat, start_joint_state,
                    collision_objects=scene_diff_objects, plan_only=True,
                )
                report["pregrasp_result"] = pregrasp_goal

            if not pregrasp_goal["success"]:
                report["ok"] = False
                raise RuntimeError("pregrasp planning failed")

            pregrasp_trajectory = pregrasp_goal.get("trajectory") or {}
            pregrasp_points = _trajectory_points_retimed(
                pregrasp_trajectory.get("points"),
                start_time_s=via_last_time,
                reference_positions=via_last_positions,
            )
            # via 前缀段并入 pregrasp 轨迹: 下游(final_approach/grasp_close/lift)
            # 的时间边界与状态接续自动生效
            pregrasp_trajectory = {
                "joint_names": list(pregrasp_trajectory.get("joint_names") or RIGHT_ARM_JOINTS),
                "points": list(via_prefix_points) + list(pregrasp_points),
            }
            pregrasp_last_positions = _trajectory_last_positions(pregrasp_trajectory)
            pregrasp_last_time = _trajectory_last_time_s(pregrasp_trajectory)
            pregrasp_state_map = dict(zip(RIGHT_ARM_JOINTS, pregrasp_last_positions.tolist()))
            # 阶段边界(供 viewer 阶段条): 无 via 时与旧回退推导(0.0→pregrasp 末)等价
            pregrasp_goal["t_start_s"] = via_last_time
            pregrasp_goal["t_end_s"] = (_trajectory_last_time_s({"points": pregrasp_points})
                                        if pregrasp_points else via_last_time)

            # Non-target meshes stay solid; only the selected target becomes
            # touchable after the approach has been validated.
            if strict_checker is not None:
                _exempt_obstacle_ids = _set_strict_hand_contact_phase(
                    node, args, active_obstacle_boxes, 'final_insert')
                report['hand_object_contact'].update({
                    'post_pregrasp_exempted_obstacle_ids': list(_exempt_obstacle_ids),
                    'exempted_obstacle_ids': list(_exempt_obstacle_ids),
                    'note': 'only target-hand contact allowed after pregrasp; non-target meshes remain solid',
                })

            # IK-first 单段直达: 终点=精确 IK 解, 跳过原段2(Cartesian 接近)和段2b(精修)
            emit_progress('final_approach')
            _is_ik_first = not args.two_stage and (report.get("ik_first_result") or {}).get("success")
            _insert_end_pos = None
            if _is_ik_first:
                # IK-first + 抓取深度插入段: 接触中心到达抓取点后, 沿(最终)接近方向
                # 再前进 VLG gripper_depths 的距离; 插入过程 GPU 真实 mesh 逐点检查
                # (障碍为桌面/非目标原始点云), 任何碰撞即判定候选失败.
                report["precision_note"] = "IK-first: 终点=精确IK解 + 抓取深度插入段"
                _depth = None
                try:
                    _gd = result.get("gripper_depths")
                    if _gd is not None and idx < len(_gd):
                        _depth = float(np.asarray(_gd)[idx])
                except Exception:
                    _depth = None
                _INSERT_DISABLED = True  # 2026-09-12: 临时关闭深度插入段; 恢复: 改为 False 或回退 .bak_insert_on
                if not _INSERT_DISABLED and _depth is not None and _depth > 1e-4 and gpu_checker is not None:
                    _ins_axis = np.asarray(grasp_rot[:, 0], dtype=np.float64)  # 最终(可能投影后)接近方向
                    _ins_pos = np.asarray(grasp_pos, dtype=np.float64) + _ins_axis * _depth
                    # 与段2/lift 相同: 显式传姿态约束(默认分支会把 ROS Quaternion 消息当列表下标)
                    _ins_constraints = _orientation_constraints_for_pose(
                        node, args.base_frame, args.link_name,
                        grasp_quat, args.final_orientation_tolerance_rad)
                    cartesian_result = _compute_cartesian_path(
                        node, args, pregrasp_state_map,
                        [_pose_msg(_ins_pos, grasp_quat)],
                        collision_objects=_ompl_collision,
                        path_constraints=_ins_constraints,
                        max_step_m=0.005,  # 5mm 细插补, 保证 GPU 逐点检查密度
                    )
                    if not cartesian_result["success"]:
                        report["ok"] = False
                        report["grasp_insert_result"] = {
                            "success": False, "depth_m": _depth,
                            "from_position": np.asarray(grasp_pos).tolist(),
                            "to_position": _ins_pos.tolist(),
                            "error_code": cartesian_result.get("error_code"),
                            "fraction": cartesian_result.get("fraction"),
                        }
                        raise RuntimeError(
                            "grasp insert: Cartesian along approach failed "
                            f"(depth {_depth * 1000:.0f}mm, "
                            f"fraction {cartesian_result.get('fraction'):.3f})")
                    _ins_pts = (cartesian_result.get("trajectory") or {}).get("points") or []
                    if _ins_pts:
                        _gpu_ins = gpu_checker.check_trajectory(
                            [p["positions"] for p in _ins_pts], o6_ps or {})
                        _n_col = sum(1 for r in _gpu_ins if not r["collision_free"])
                        if _n_col > 0:
                            report["failure_stage"]="path_collision"
                            _first = next(i for i, r in enumerate(_gpu_ins)
                                          if not r["collision_free"])
                            report["ok"] = False
                            report["grasp_insert_result"] = {
                                "success": False, "depth_m": _depth,
                                "from_position": np.asarray(grasp_pos).tolist(),
                                "to_position": _ins_pos.tolist(),
                                "collision_at_point": _first,
                                "colliding": _gpu_ins[_first]["colliding"],
                            }
                            raise RuntimeError(
                                f"grasp insert: GPU collision at point {_first} "
                                f"(depth {_depth * 1000:.0f}mm): "
                                f"{_gpu_ins[_first]['colliding']}")
                    _insert_end_pos = _ins_pos
                    report["grasp_insert_result"] = {
                        "success": True, "depth_m": _depth,
                        "from_position": np.asarray(grasp_pos).tolist(),
                        "to_position": _ins_pos.tolist(),
                        "axis": _ins_axis.tolist(),
                        "fraction": cartesian_result.get("fraction"),
                        "trajectory_points": len(_ins_pts),
                    }
                    report["grasp"]["insert_depth_m"] = _depth
                    report["grasp"]["insert_position"] = _ins_pos.tolist()
                    report["grasp"]["motion_mode"] = "ik_first_contact_center_plus_depth_insert"
                else:
                    _reason = ("gripper_depths 缺失或为 0" if not (_depth and _depth > 1e-4)
                               else "GPU 检查器不可用, 无法对目标物做插入碰撞检查")
                    cartesian_result = {"success": True, "trajectory": None,
                                        "skipped": "ik_first", "insert_skipped": _reason}
                    report["grasp_insert_result"] = {"success": None, "skipped": _reason}
                    report["grasp"]["motion_mode"] = "ik_first_contact_center"
            else:
                # ===== 段2: Cartesian 沿接近方向 5cm(仅两段式) =====
                final_waypoint = _pose_msg(grasp_pos, grasp_quat)
                final_constraints = _orientation_constraints_for_pose(
                    node, args.base_frame, args.link_name,
                    grasp_quat, args.final_orientation_tolerance_rad,
                )
                cartesian_result = _compute_cartesian_path(
                    node, args, pregrasp_state_map,
                    [final_waypoint],
                    collision_objects=scene_diff_objects,
                    path_constraints=final_constraints,
                )
                report["final_approach_result"] = cartesian_result
                if not cartesian_result["success"]:
                    fallback_goal = _move_group_trajectory(
                        node, args, grasp_pos, grasp_quat, pregrasp_state_map,
                        collision_objects=scene_diff_objects, plan_only=True,
                    )
                    report["final_approach_fallback_result"] = fallback_goal
                    if not fallback_goal["success"]:
                        if args.two_stage:
                            raise RuntimeError("final approach planning failed")
                        cartesian_result = {"success": True, "fraction": 0.0,
                                            "trajectory": None, "skipped": True}
                    else:
                        cartesian_result = {"success": True, "fraction": 0.0,
                                            "trajectory": fallback_goal.get("trajectory"), "fallback": True}

            final_trajectory = cartesian_result.get("trajectory") or {}
            final_points = _trajectory_points_retimed(
                final_trajectory.get("points"),
                start_time_s=pregrasp_last_time,
                reference_positions=pregrasp_last_positions,
            )
            combined_names = list((pregrasp_trajectory.get("joint_names") or
                                   final_trajectory.get("joint_names") or RIGHT_ARM_JOINTS))
            combined_points = list(pregrasp_trajectory.get("points") or []) + list(final_points or [])
            # via 中间位置段在前(按链路顺序), 之后 pregrasp/final_approach/grasp_close/lift
            segments = dict(via_segments)
            segments["pregrasp"] = pregrasp_goal
            segments["final_approach"] = cartesian_result
            if report.get("grasp_insert_result"):
                segments["grasp_insert"] = report["grasp_insert_result"]

            # --- strict 前插收尾段: 撤退终点(=OMPL 终点) → final_insert 允许的
            # 最深贴靠位。闭手静止窗口因此发生在贴靠位而非撤退位, 真机闭手
            # 不再差几毫米贴不到物体。合并后由 strict 相位复核按 final_insert
            # 口径(手接触豁免+凸包不限深)逐点检查本段。 ---
            if strict_checker is not None and _strict_insert.get('insert_m', 0.0) >= 0.002:
                _si_pos = np.asarray(_strict_insert['target_position'], dtype=float)
                _si_constraints = _orientation_constraints_for_pose(
                    node, args.base_frame, args.link_name,
                    grasp_quat, args.final_orientation_tolerance_rad)
                _si_cart = _compute_cartesian_path(
                    node, args, pregrasp_state_map,
                    [_pose_msg(_si_pos, grasp_quat)],
                    collision_objects=_ompl_collision,
                    path_constraints=_si_constraints,
                    max_step_m=0.005,  # 5mm 细插补, 保证 final_insert 逐点检查密度
                )
                _si_pts = (_si_cart.get("trajectory") or {}).get("points") or []
                if not _si_cart.get("success") or not _si_pts:
                    report["failure_stage"] = "strict_insert_failed"
                    raise RuntimeError(
                        f"strict final-insert Cartesian along approach failed "
                        f"(insert {_strict_insert['insert_m'] * 1000:.0f}mm, "
                        f"fraction {_si_cart.get('fraction')})")
                _si_points = _trajectory_points_retimed(
                    _si_pts,
                    start_time_s=pregrasp_last_time,
                    reference_positions=pregrasp_last_positions,
                )
                combined_points.extend(_si_points)
                segments["strict_insert"] = {
                    "success": True,
                    "insert_m": float(_strict_insert["insert_m"]),
                    "from_position": np.asarray(grasp_pos, dtype=float).tolist(),
                    "to_position": _si_pos.tolist(),
                    "fraction": _si_cart.get("fraction"),
                    "trajectory_points": len(_si_points),
                    "t_start_s": pregrasp_last_time,
                    "t_end_s": (float(_si_points[-1]["time_from_start_s"])
                                if _si_points else pregrasp_last_time),
                }
                _insert_end_pos = _si_pos
                report["grasp"]["strict_insert_m"] = float(_strict_insert["insert_m"])
                report["grasp"]["insert_position"] = _si_pos.tolist()

            if strict_checker is not None:
                insert_positions = [pregrasp_last_positions.tolist()] + [
                    p['positions'] for p in combined_points
                    if float(p['time_from_start_s']) > pregrasp_last_time]
                insert_check = _check_moveit_path(node, args, insert_positions)
                report['insert_moveit_trajectory_check'] = insert_check
                if not insert_check['valid']:
                    report['failure_stage'] = 'insert_mesh_collision'
                    raise RuntimeError('final insert collides with non-target mesh or robot')

            final_end_t = float(combined_points[-1]["time_from_start_s"]) if combined_points else float(pregrasp_last_time)
            final_last_pos = _trajectory_last_positions({"joint_names": combined_names, "points": combined_points})
            hold_end_t = None
            grasp_hand_angles = None
            try:
                _hj = result.get("hand_joint_angles")
                if _hj is not None and idx < len(_hj):
                    grasp_hand_angles = [float(v) for v in np.asarray(_hj[idx])]
            except Exception:
                pass

            if strict_checker is not None and args.grasp_hold_s > 0:
                from o6_mapping.hand_plan import calculate_hand_plan
                calibrated = calculate_hand_plan(
                    float(result['grasp_widths'][idx]), int(result['grasp_types'][idx]),
                    close_start_s=final_end_t,
                    close_end_s=final_end_t + float(args.grasp_hold_s))
                grasp_hand_angles = calibrated['close_angles']
                report['calibrated_hand_plan'] = calibrated

            # --- grasp_close: 抓取静止段(手部闭合窗口, 臂保持不动) ---
            if args.grasp_hold_s and args.grasp_hold_s > 0:
                hold_dt = 0.1
                n_hold = max(2, int(round(float(args.grasp_hold_s) / hold_dt)))
                hold_static = [float(v) for v in final_last_pos.tolist()]
                for k in range(1, n_hold + 1):
                    combined_points.append({
                        "positions": list(hold_static),
                        "velocities": [0.0] * len(combined_names),
                        "accelerations": [0.0] * len(combined_names),
                        "time_from_start_s": final_end_t + k * hold_dt,
                    })
                hold_end_t = final_end_t + n_hold * hold_dt
                segments["grasp_close"] = {
                    "success": True,
                    "hold_s": float(args.grasp_hold_s),
                    "t_start_s": final_end_t,
                    "t_end_s": hold_end_t,
                    "hand_joint_angles": grasp_hand_angles,
                    "note": "静止窗口内执行手部闭合; strict 角度来自统一标定手部计划",
                }

            close_hand, closed_attached = None, None
            if strict_checker is not None:
                _exempt_obstacle_ids = _set_strict_hand_contact_phase(
                    node, args, active_obstacle_boxes, 'closing')
                if hold_end_t is not None:
                    close_hand, closed_attached = _prepare_strict_carry_hand(
                        node, args, strict_checker, grasp_hand_angles, report,
                        final_last_pos.tolist(), o6_ps)
                else:
                    close_hand, closed_attached = o6_ps, args._o6_attached
                _exempt_obstacle_ids = _set_strict_hand_contact_phase(
                    node, args, active_obstacle_boxes, 'carry')

            # --- lift: 抬升段(世界+Z, 携物撤离; 基准=抓取/插入终点位, 非 pregrasp 位) ---
            emit_progress('lift_planning')
            if args.lift_height_m and args.lift_height_m > 0:
                _lift_base = _insert_end_pos if _insert_end_pos is not None else np.asarray(grasp_pos, dtype=np.float64)
                lift_pos = np.array([_lift_base[0], _lift_base[1], float(_lift_base[2]) + float(args.lift_height_m)], dtype=np.float64)
                state_map = dict(zip(RIGHT_ARM_JOINTS, final_last_pos.tolist()))
                lift_constraints = _orientation_constraints_for_pose(
                    node, args.base_frame, args.link_name,
                    np.asarray(target_quat, dtype=np.float64),
                    args.final_orientation_tolerance_rad,
                )
                lift_cart = _lift_cartesian_path(
                    node, args, state_map, lift_pos, target_quat,
                    scene_diff_objects, lift_constraints)
                lift_traj = lift_cart.get("trajectory") or {}
                if not lift_cart.get("success"):
                    lift_fb = _move_group_trajectory(
                        node, args, lift_pos, target_quat, state_map,
                        collision_objects=scene_diff_objects, plan_only=True,
                        planning_phase='carry', hand_attached=closed_attached,
                    )
                    if not lift_fb.get("success"):
                        raise RuntimeError("lift planning failed")
                    lift_traj = lift_fb.get("trajectory") or {}
                    segments["lift"] = {"success": True, "fallback": True}
                else:
                    segments["lift"] = {"success": True, "fraction": lift_cart.get("fraction")}
                if strict_checker is not None and _POST_GRASP_COLLISION_CHECKS_ENABLED:
                    carry_check = _check_moveit_path(node, args,
                        [final_last_pos.tolist()] + [p['positions'] for p in lift_traj.get('points', [])])
                    report['lift_moveit_trajectory_check'] = carry_check
                    if not carry_check['valid']:
                        report['failure_stage'] = 'lift_path_collision'
                        raise RuntimeError('carry path invalid in MoveIt/O6 mesh scene')
                if not _POST_GRASP_COLLISION_CHECKS_ENABLED:
                    report['lift_moveit_trajectory_check'] = _disabled_post_grasp_check('lift')
                lift_start = hold_end_t if hold_end_t is not None else final_end_t
                lift_points = _trajectory_points_retimed(
                    lift_traj.get("points"),
                    start_time_s=lift_start,
                    reference_positions=final_last_pos,
                )
                combined_points.extend(lift_points or [])
                segments["lift"]["t_start_s"] = lift_start
                segments["lift"]["t_end_s"] = (float(combined_points[-1]["time_from_start_s"])
                                       if combined_points else None)
                segments["lift"]["height_m"] = float(args.lift_height_m)
                report["lift_result"] = {"target_position": lift_pos.tolist(),
                                     "mode": "cartesian" if not segments["lift"].get("fallback") else "fallback"}

            combined_trajectory = {
                "joint_names": combined_names,
                "points": combined_points,
            }

            if strict_checker is not None and not args.manual_collision_review:
                # 合并轨迹逐段复核: pregrasp 之后/合手静止窗口之前的臂运动段
                # (两段式 final_approach / strict 前插收尾段)。via/pregrasp 已
                # 分段检查, hold 静止段(closing)已做 MoveIt 手型扫掠检查, lift 以静止点云按
                # carry 相位复核 — 此处补齐唯一未复核的拼接段。
                emit_progress('trajectory_validation')
                _pre_t_end = float((segments.get("pregrasp") or {}).get("t_end_s") or 0.0)
                _final_seg = [p for p in combined_points
                              if _pre_t_end < float(p["time_from_start_s"]) <= final_end_t]
                if _final_seg:
                    # 前插收尾段按 final_insert 相位判定(手部允许接触目标,
                    # 凸包穿透不设上限, 臂部零容忍); 两段式 final_approach 段
                    # = 贴合段(<= pregrasp_offset 直线插入), 按 approach 相位判定
                    # (手部 1mm 净距); 桌面棱柱全相位严格不变。
                    _seg_key = 'final_insert' if 'strict_insert' in segments else 'final_approach'
                    _seg_phase = 'final_insert' if _seg_key == 'final_insert' else 'approach'
                    _fa = strict_checker.check_path(
                        [p["positions"] for p in _final_seg], o6_ps, phase=_seg_phase)
                    report.setdefault('strict_phase_checks', {})[_seg_key] = _fa
                    if not _fa['collision_free']:
                        report['failure_stage'] = (
                            'strict_final_insert_collision' if _seg_key == 'final_insert'
                            else 'strict_final_approach_collision')
                        raise RuntimeError(
                            f"strict grasp {_seg_key} collision at waypoint "
                            f"{_fa['trajectory_index']}: {_fa['violations'][:2]}")
                # Closing already passed mandatory MoveIt mesh checks above;
                # target-hand contact is allowed, all other mesh pairs remain active.
                closing_check = report.get('moveit_closing_check')
                report.setdefault('strict_phase_checks', {})['closing'] = (
                    {**closing_check, 'collision_free': closing_check['valid'],
                     'collision_check': 'moveit_mesh_sweep'} if closing_check else
                    {'collision_free': True, 'checked': 0, 'phase': 'closing',
                     'skipped': 'no_closing_window'})

                lift_result = {'collision_free': True, 'checked': 0}
                lift = segments.get('lift') or {}
                if lift.get('success') and _POST_GRASP_COLLISION_CHECKS_ENABLED:
                    lift_points = [p for p in combined_points
                                   if float(p['time_from_start_s']) > float(lift['t_start_s'])]
                    previous = np.asarray(final_last_pos, dtype=float)
                    for waypoint_index, point in enumerate(lift_points):
                        q = np.asarray(point['positions'], dtype=float)
                        n = max(1, int(np.ceil(np.max(np.abs(q - previous)) / .01)))
                        for step in range(1, n + 1):
                            qi = previous + (q - previous) * (step / n)
                            # 点云不随手移动: 目标保持观测原位, carry 相位仅豁免
                            # 手部与原位目标的接触(抬升起点), 抬离后手自然远离
                            state = strict_checker.check(qi, close_hand, phase='carry')
                            lift_result['checked'] += 1
                            if not state['collision_free']:
                                lift_result.update(state, waypoint_index=waypoint_index)
                                break
                        if not lift_result['collision_free']:
                            break
                        previous = q
                report['strict_phase_checks']['lift'] = lift_result
                if not lift_result['collision_free']:
                    report['failure_stage'] = 'strict_lift_collision'
                    raise RuntimeError(f"strict grasp lift collision: {lift_result['violations'][:2]}")

            if strict_checker is not None and args.manual_collision_review:
                report['strict_phase_checks'] = {
                    'skipped': True, 'reason': 'operator_reviews_combined_trajectory'}

            if not _POST_GRASP_COLLISION_CHECKS_ENABLED:
                phase_checks = report.setdefault('strict_phase_checks', {})
                for phase in ('closing', 'lift'):
                    phase_checks[phase] = _disabled_post_grasp_check(phase)
                report.setdefault('moveit_closing_check', _disabled_post_grasp_check('closing'))
                report.setdefault('lift_moveit_trajectory_check', _disabled_post_grasp_check('lift'))

            # --execute 模式: 将组合轨迹发送到控制器真实执行
            if args.execute:
                # 重采样为 20ms 细轨迹, 减少 splines 插值振荡(振动源)
                combined_points = _resample_trajectory_fine(combined_points, target_dt=0.02)
                from control_msgs.action import FollowJointTrajectory
                from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
                from builtin_interfaces.msg import Duration
                traj_msg = JointTrajectory()
                traj_msg.joint_names = list(combined_names)
                for pt in combined_points:
                    jp = JointTrajectoryPoint()
                    jp.positions = [float(v) for v in pt["positions"]]
                    jp.velocities = [float(v) for v in pt.get("velocities", [0.0]*len(combined_names))]
                    jp.accelerations = [float(v) for v in pt.get("accelerations", [0.0]*len(combined_names))]
                    tfs = float(pt.get("time_from_start_s", 0.0))
                    jp.time_from_start = Duration(sec=int(tfs), nanosec=int((tfs % 1.0) * 1e9))
                    traj_msg.points.append(jp)

                action_client = rclpy.action.ActionClient(
                    node, FollowJointTrajectory,
                    "/right_joint_trajectory_controller/follow_joint_trajectory")
                if not action_client.wait_for_server(timeout_sec=20.0):
                    raise RuntimeError("follow_joint_trajectory action server unavailable")
                goal_msg = FollowJointTrajectory.Goal()
                goal_msg.trajectory = traj_msg
                goal_handle = None
                result_future = None
                exec_error = None
                try:
                    send_future = action_client.send_goal_async(goal_msg)
                    rclpy.spin_until_future_complete(node, send_future, timeout_sec=10.0)
                    goal_handle = send_future.result()
                    if goal_handle is None or not goal_handle.accepted:
                        raise RuntimeError("trajectory goal rejected by controller")
                    _register_active_goal(node, goal_handle)
                    result_future = goal_handle.get_result_async()
                    rclpy.spin_until_future_complete(node, result_future, timeout_sec=args.command_timeout_s)
                    exec_result = result_future.result().result
                    report["execution_result"] = {
                        "error_code": int(exec_result.error_code),
                        "error_string": str(exec_result.error_string),
                    }
                except BaseException as exc:
                    exec_error = exc
                    raise
                finally:
                    _register_active_goal(None, None)
                    # 目标已提交但异常退出/未完成时必须取消: 否则控制器会跑完整条轨迹
                    if goal_handle is not None and (exec_error is not None
                                                    or result_future is None
                                                    or not result_future.done()):
                        try:
                            cf = goal_handle.cancel_goal_async()
                            rclpy.spin_until_future_complete(node, cf, timeout_sec=2.0)
                        except Exception:
                            pass
                action_client.destroy()

            report["move_group_result"] = {
                "success": True,
                "plan_only": not args.execute,
                "trajectory_points": int(len(combined_trajectory["points"])),
                "trajectory": combined_trajectory,
                "segments": segments,
            }
            report["ok"] = True
        else:
            result = _send_move_group(
                node,
                args,
                target_pos,
                target_quat,
                start_joint_state,
                collision_objects=scene_diff_objects,
            )
            report["move_group_result"] = result
            report["ok"] = bool(result["success"])
        return_code = 0 if report["ok"] else 2
    except _SceneOnlyComplete:
        pass
    except Exception as exc:
        report["ok"] = False
        report["error"] = str(exc)
        report.setdefault('failure_stage','system_error')
        return_code = 2
    finally:
        # 恢复 ACM: 豁免是持久的场景状态, 不恢复会污染 move_group 后续规划
        if _exempt_obstacle_ids:
            try:
                _allow_hand_object_contact(node, _exempt_obstacle_ids, args, allowed=False)
            except Exception as acm_exc:  # noqa: BLE001
                print(f"[warn] ACM restore failed: {acm_exc}")
        node.destroy_node()
        rclpy.shutdown()

    emit_progress('writing_report')
    report_path = write_json(args.output, report)
    print(f"report={report_path}")
    print(json.dumps({"ok": report["ok"], "mode": report["mode"], "error": report.get("error"), "move_group_result": report.get("move_group_result")}, ensure_ascii=False))
    return return_code


if __name__ == "__main__":
    raise SystemExit(main())
