#!/usr/bin/env python3
"""Create a contact-driven cod27 chassis with Menagerie-style omni casters.

The checked-in cod27 SDF is a useful visual conversion, but all four wheel
assemblies are fixed to ``baselink`` and the chassis is driven by
``PointMassControl``.  This script moves the existing wheel visuals into
separate links and adds the physical joint/contact tree:

* two steerable 100 mm rubber drive wheels;
* two passive omni support wheels with 20 independently rotating rollers each.

The omni wheel dimensions and roller layout follow MuJoCo Menagerie's
``robot_soccer_kit`` model, scaled to the 135 mm wheel used by this robot.
"""

from __future__ import annotations

import argparse
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


WHEEL_SCALE = 1.95652173913
ROLLER_RADIUS = 0.0117391304348
ROLLER_LENGTH = 0.00782608695652
ROLLER_RADIAL_OFFSET = 0.0285 * WHEEL_SCALE
ROLLER_Z = 0.0075
ROLLER_COUNT = 20
ROLLER_MASS = 0.0034

DRIVE_WHEEL_RADIUS = 0.05
DRIVE_WHEEL_WIDTH = 0.025
BODY_GROUND_CLEARANCE = 0.005

BODY_POSES = {
    "Angle_1": "0.193667761763 -0.217319173554 0.178985659933 0 0 0",
    "Speed_1": "0.180862563871 -0.215077097071 0.0707856599334 "
    "-1.57079632679 1.396263401595 0",
    "Angle_2": "-0.196332238237 0.172680826446 0.178985659933 0 0 0",
    "Speed_2": "-0.183527040346 0.170438749963 0.0707856599334 "
    "-1.57079632679 -2.968258572949 0",
    "Omni_1": "-0.21646730904 -0.235897952576 0.0881856599332 "
    "-0.680678408278 1.57079632679 0",
    "Omini_2": "0.213802832565 0.191259605468 0.0881856599331 "
    "0.680678408278 -1.57079632679 0",
}

# 驱动轮/支撑轮轮心高度（相对 baselink），直接取自 BODY_POSES，避免两处漂移。
DRIVE_AXLE_Z = float(BODY_POSES["Speed_1"].split()[2])
SUPPORT_AXLE_Z = float(BODY_POSES["Omni_1"].split()[2])

# 轮地接触面高度：以驱动轮为准（轮心 - 轮半径）。
GROUND_CONTACT_Z = DRIVE_AXLE_Z - DRIVE_WHEEL_RADIUS

# 支撑轮接触面与驱动轮接触面的高度差（正数=支撑轮更高/更不着力）。
# 这个量非常敏感，必须严格共面，实测（平地台架，1 m/s 直线 + 2.5 rad/s 自转）：
#   -0.1 mm（支撑轮偏低）：载荷全压到支撑轮，驱动轮卸载打滑，
#                          直线跟踪 97% -> 84%，车头慢慢偏出 90°+
#    0.0 mm（严格共面）  ：直线 1.000 m/s、速度波纹 0.00%、横向误差 0、航向零漂移，
#                          自转跟踪 94.4%、波纹 0.26%、0.5 s 起到 90%
#   +0.2 mm（支撑轮偏高）：车身在两个驱动轮上晃（rocking），出现 3.6% 的近乎停顿采样
SUPPORT_CONTACT_CLEARANCE = 0.0

# 支撑轮外缘半径（滚轮中心圆 + 滚轮半径），用于外观/包络参考。
SUPPORT_OUTER_RADIUS = ROLLER_RADIAL_OFFSET + ROLLER_RADIUS

# 球体支撑的实际半径：由"接触面与驱动轮同高再抬高一点"反推，而不是直接用
# 滚轮外缘半径。
SUPPORT_SPHERE_RADIUS = (
    SUPPORT_AXLE_Z - GROUND_CONTACT_Z - SUPPORT_CONTACT_CLEARANCE
)
# 只保留到纳米级：0.0674 这个数本身就是"与驱动轮严格共面"的解，
# 更低的位只是浮点噪声，写进模型文件反而难看。
SUPPORT_SPHERE_RADIUS = round(SUPPORT_SPHERE_RADIUS, 9)

WHEEL_POSITIONS = {
    "Speed_1": (0.180862563871, -0.215077097071),
    "Speed_2": (-0.183527040346, 0.170438749963),
}

WHEEL_VISUAL_OWNER = {
    "Angle_1": re.compile(r"(?:^|__)Angle_1_visual_"),
    "Speed_1": re.compile(r"(?:^|__)Speed_1_visual_"),
    "Angle_2": re.compile(r"(?:^|__)Angle_2_visual_"),
    "Speed_2": re.compile(r"(?:^|__)Speed_2_visual_"),
    "Omni_1": re.compile(
        r"(?:^|__)(?:Omni_1_visual_|menagerie_omni_omni_1_)"
    ),
    "Omini_2": re.compile(
        r"(?:^|__)(?:Omini_2_visual_|menagerie_omni_omini_2_)"
    ),
}

LINK_INERTIA = {
    "Angle_1": (0.20544499489025275, 0.000373, 0.000391, 0.000357),
    "Angle_2": (0.20544499489025281, 0.000373, 0.000391, 0.000357),
    "Speed_1": (0.18281700883627641, 0.000130, 0.000130, 0.000192),
    "Speed_2": (0.18281700883627641, 0.000130, 0.000130, 0.000192),
    # The source Omni link mass includes its 20 roller assemblies. Split that
    # mass between the hub/fork and the now independent roller links below.
    "Omni_1": (0.20, 0.000387, 0.000386, 0.000703),
    "Omini_2": (0.20, 0.000387, 0.000386, 0.000703),
}

# 支撑轮建模方式：
#   "sphere"  —— 轮毂 link 上只放一个低摩擦球体碰撞（滚轮仅保留外观）。
#                40 个滚轮 body/joint 全部消失，物理每步的广义坐标和接触点
#                数量大幅下降，RTF 从 ~0.66 回到 1 以上，转向也不再有滚轮
#                啃地带来的阻力和高频抖动。
#   "rollers" —— 20 个滚轮各自带 revolute 关节和圆柱碰撞（真实但很贵）。
SUPPORT_MODE = "sphere"

# 球体支撑的摩擦系数。支撑轮只负责承重，横向阻力越小越接近理想全向轮；
# 留一点点摩擦避免完全无约束时的数值漂移。
SUPPORT_SPHERE_MU = 0.05

# 关节速度上限必须 >= OmniDrive 的对应上限，否则插件要的速率会被限位截掉。
STEER_JOINT_VELOCITY = 25.0     # rad/s，对应 max_steer_velocity
WHEEL_JOINT_VELOCITY = 60.0     # rad/s，对应 max_wheel_velocity（60*0.05=3.0 m/s）

# OmniDrive 插件调参（实测值，改这里才会写进生成的模型）
PLUGIN_TUNING = (
    ("max_steer_velocity", "25.0",
     "25 rad/s ≈ 1430 °/s。实测导航时 cmd_vel 方向变化折算出的转向需求约\n"
     "           10.4 rad/s，原始值 9.0 追不上，转向误差永远进不了容差窗口；25 给急转\n"
     "           和高速都留出余量。必须同步抬高 Angle_*_joint 的 <velocity> 限位。"),
    ("max_wheel_velocity", "60.0",
     "60 rad/s * 轮半径 0.05 m = 3.0 m/s chassis 极速上限。\n"
     "           必须同步抬高 Speed_*_joint 的 <velocity> 限位。"),
    ("steer_gain", "30.0",
     "转向 P 增益。dt=0.002 时单步收敛 6%，稳定且不振荡（稳定上限 gain*dt<2）。"),
    ("steer_tolerance", "0.01",
     "只作为转向电机的死区（防止在目标角附近无限微调），不再用来门控驱动轮\n"
     "           转速；轮速按 cos(误差) 连续衰减。调小可以让对正更精确。"),
    ("cmd_timeout", "0",
     ">0 时：超过该秒数（仿真时间）没有新 cmd_vel 就停车。\n"
     "           0 = 保持最后一条指令（与改动前行为一致）。"),
    ("cmd_filter_tau", "0.04",
     "指令低通时间常数（秒，仿真时间）。导航栈每周期都在改 cmd_vel 方向，\n"
     "           不滤波的话每个采样都变成新的转向目标，模块永远在追。0 = 关闭。"),
    ("max_wheel_acceleration", "100.0",
     "轮速加速度上限（rad/s^2）：100 约合车体 5 m/s^2。速度伺服本来可以\n"
     "           瞬间跳到目标转速，所需力远超轮胎附着极限，表现为空转+车身抖动。0 = 不限。"),
    ("flip_enter_angle", "1.7453292519943295",
     "180° 翻转的滞回阈值（弧度，100° / 80°）：误差超过 100° 才翻转轮向，\n"
     "           回到 80° 以内才翻回来，避免误差在 90° 附近来回翻导致轮子正反转抖振。"),
    ("flip_release_angle", "1.3962634015954636", None),
)

# 传感器降配：导航栈用不到 20 Hz/1875 线的 mid360 和工业相机流，
# 全开会把 RTF 再拉低一截。生成时统一改写，避免重新生成模型时把这些
# 性能调参丢掉。
SENSOR_TEXT_OVERRIDES = (
    ('update_rate="20" samples="1875"', 'update_rate="10" samples="312"'),
)
CAMERA_BLOCK_NAME = "industrial_camera"
CAMERA_DISABLE_COMMENT = "Camera stream is not used by the navigation stack."


def parse_pose(text: str) -> np.ndarray:
    values = [float(value) for value in (text or "0 0 0 0 0 0").split()]
    if len(values) != 6:
        raise ValueError(f"Invalid SDF pose: {text!r}")
    transform = np.eye(4)
    transform[:3, :3] = Rotation.from_euler("xyz", values[3:]).as_matrix()
    transform[:3, 3] = values[:3]
    return transform


def pose_text(transform: np.ndarray) -> str:
    rpy = Rotation.from_matrix(transform[:3, :3]).as_euler("xyz")
    values = np.concatenate([transform[:3, 3], rpy])
    return " ".join(f"{value:.12g}" for value in values)


def child_text(parent: ET.Element, name: str, default: str = "") -> str:
    child = parent.find(name)
    return default if child is None else (child.text or default)


def set_text(parent: ET.Element, name: str, text: str) -> ET.Element:
    child = parent.find(name)
    if child is None:
        child = ET.SubElement(parent, name)
    child.text = text
    return child


def inertial(link: ET.Element, mass: float, ixx: float, iyy: float, izz: float) -> None:
    element = ET.SubElement(link, "inertial")
    ET.SubElement(element, "pose").text = "0 0 0 0 0 0"
    ET.SubElement(element, "mass").text = f"{mass:.12g}"
    inertia = ET.SubElement(element, "inertia")
    for name, value in (
        ("ixx", ixx),
        ("iyy", iyy),
        ("izz", izz),
        ("ixy", 0.0),
        ("ixz", 0.0),
        ("iyz", 0.0),
    ):
        ET.SubElement(inertia, name).text = f"{value:.12g}"


def friction(surface: ET.Element, mu: float, mu2: float) -> None:
    friction_element = ET.SubElement(surface, "friction")
    ode = ET.SubElement(friction_element, "ode")
    ET.SubElement(ode, "mu").text = f"{mu:.6g}"
    ET.SubElement(ode, "mu2").text = f"{mu2:.6g}"
    ET.SubElement(ode, "slip1").text = "0"
    ET.SubElement(ode, "slip2").text = "0"


def collision_cylinder(
    link: ET.Element,
    name: str,
    pose: np.ndarray | str,
    radius: float,
    length: float,
    mu: float,
) -> None:
    collision = ET.SubElement(link, "collision", {"name": name})
    ET.SubElement(collision, "pose").text = (
        pose if isinstance(pose, str) else pose_text(pose)
    )
    geometry = ET.SubElement(collision, "geometry")
    cylinder = ET.SubElement(geometry, "cylinder")
    ET.SubElement(cylinder, "radius").text = f"{radius:.12g}"
    ET.SubElement(cylinder, "length").text = f"{length:.12g}"
    surface = ET.SubElement(collision, "surface")
    friction(surface, mu, mu)


def collision_box(
    link: ET.Element, name: str, pose: np.ndarray | str, size: tuple[float, float, float]
) -> None:
    collision = ET.SubElement(link, "collision", {"name": name})
    ET.SubElement(collision, "pose").text = (
        pose if isinstance(pose, str) else pose_text(pose)
    )
    geometry = ET.SubElement(collision, "geometry")
    box = ET.SubElement(geometry, "box")
    ET.SubElement(box, "size").text = " ".join(f"{value:.12g}" for value in size)


def collision_sphere(
    link: ET.Element, name: str, pose: np.ndarray | str, radius: float, mu: float
) -> None:
    collision = ET.SubElement(link, "collision", {"name": name})
    ET.SubElement(collision, "pose").text = (
        pose if isinstance(pose, str) else pose_text(pose)
    )
    geometry = ET.SubElement(collision, "geometry")
    sphere = ET.SubElement(geometry, "sphere")
    ET.SubElement(sphere, "radius").text = f"{radius:.12g}"
    surface = ET.SubElement(collision, "surface")
    friction(surface, mu, mu)


def visual_mesh(
    link: ET.Element, name: str, pose: str, uri: str, scale: float = 1.0
) -> None:
    visual = ET.SubElement(link, "visual", {"name": name})
    ET.SubElement(visual, "pose").text = pose
    geometry = ET.SubElement(visual, "geometry")
    mesh = ET.SubElement(geometry, "mesh")
    ET.SubElement(mesh, "scale").text = f"{scale:.12g} {scale:.12g} {scale:.12g}"
    ET.SubElement(mesh, "uri").text = uri


def joint(
    model: ET.Element,
    name: str,
    joint_type: str,
    parent: str,
    child: str,
    pose: str,
    axis: str,
    effort: float,
    velocity: float,
    damping: float,
    velocity_comment: str | None = None,
) -> None:
    element = ET.SubElement(model, "joint", {"name": name, "type": joint_type})
    ET.SubElement(element, "pose", {"relative_to": parent}).text = pose
    ET.SubElement(element, "parent").text = parent
    ET.SubElement(element, "child").text = child
    axis_element = ET.SubElement(element, "axis")
    ET.SubElement(axis_element, "xyz").text = axis
    limit = ET.SubElement(axis_element, "limit")
    ET.SubElement(limit, "lower").text = "-1.7976931348623157e308"
    ET.SubElement(limit, "upper").text = "1.7976931348623157e308"
    ET.SubElement(limit, "effort").text = f"{effort:.12g}"
    if velocity_comment:
        limit.append(ET.Comment(f" {velocity_comment} "))
    ET.SubElement(limit, "velocity").text = f"{velocity:.12g}"
    dynamics = ET.SubElement(axis_element, "dynamics")
    ET.SubElement(dynamics, "damping").text = f"{damping:.9g}"
    ET.SubElement(dynamics, "friction").text = f"{min(damping, 0.001):.9g}"


def body_with_pose(model: ET.Element, name: str) -> ET.Element:
    link = ET.SubElement(model, "link", {"name": name})
    ET.SubElement(link, "pose", {"relative_to": f"{name}_joint"}).text = (
        "0 0 0 0 0 0"
    )
    return link


def owner_for_visual(name: str) -> str | None:
    for owner, pattern in WHEEL_VISUAL_OWNER.items():
        if pattern.search(name):
            return owner
    return None


def move_visuals(
    base: ET.Element, model: ET.Element, body_transforms: dict[str, np.ndarray]
) -> dict[str, list[ET.Element]]:
    grouped: dict[str, list[ET.Element]] = {name: [] for name in body_transforms}
    remove: list[ET.Element] = []
    for visual in list(base.findall("visual")):
        owner = owner_for_visual(visual.get("name", ""))
        if owner is None:
            continue
        visual_pose = visual.find("pose")
        global_transform = parse_pose(
            visual_pose.text if visual_pose is not None else ""
        )
        local_transform = (
            np.linalg.inv(body_transforms[owner]) @ global_transform
        )
        if visual_pose is None:
            visual_pose = ET.SubElement(visual, "pose")
        visual_pose.text = pose_text(local_transform)
        grouped[owner].append(visual)
        remove.append(visual)
    for visual in remove:
        base.remove(visual)
    return grouped


def remove_previous_tf_links(model: ET.Element) -> None:
    names = set(BODY_POSES)
    for link in list(model.findall("link")):
        if link.get("name") in names:
            model.remove(link)
    for joint_element in list(model.findall("joint")):
        if (
            child_text(joint_element, "parent") in names
            or child_text(joint_element, "child") in names
        ):
            model.remove(joint_element)


def remove_stale_comments(root: ET.Element) -> None:
    stale_markers = (
        "Generated for cod_sim.",
        "TF-only wheel frames.",
        "chassis is still driven by PointMassControl",
    )
    for parent in root.iter():
        for child in list(parent):
            if (
                child.tag is ET.Comment
                and child.text
                and any(marker in child.text for marker in stale_markers)
            ):
                parent.remove(child)


def prepare_base(base: ET.Element) -> None:
    inertial_element = base.find("inertial")
    if inertial_element is None:
        raise RuntimeError("baselink has no inertial element")
    mass = inertial_element.find("mass")
    if mass is None:
        raise RuntimeError("baselink has no mass")

    moved_mass = sum(values[0] for values in LINK_INERTIA.values())
    moved_mass += ROLLER_MASS * ROLLER_COUNT * 2
    mass.text = f"{float(mass.text) - moved_mass:.12g}"

    # The original collision box extended 10.7 mm below the wheel contact
    # plane, so the chassis rested on its body and the wheels never carried
    # the load. Raise it above the wheel contact plane so contact tolerances
    # cannot leave the body dragging on the floor.
    collision = base.find("collision[@name='body_collision']")
    if collision is not None:
        box = collision.find("geometry/box/size")
        pose = collision.find("pose")
        if box is not None and pose is not None and box.text:
            height = float(box.text.split()[2])
            values = [float(value) for value in pose.text.split()]
            values[2] = (
                GROUND_CONTACT_Z + BODY_GROUND_CLEARANCE + 0.5 * height
            )
            pose.text = " ".join(f"{value:.12g}" for value in values)


def add_drive_modules(
    model: ET.Element, grouped: dict[str, list[ET.Element]]
) -> None:
    for index in (1, 2):
        angle = f"Angle_{index}"
        speed = f"Speed_{index}"
        angle_body = body_with_pose(model, angle)
        inertial(angle_body, *LINK_INERTIA[angle])
        for visual in grouped[angle]:
            angle_body.append(visual)

        speed_body = body_with_pose(model, speed)
        inertial(speed_body, *LINK_INERTIA[speed])
        for visual in grouped[speed]:
            speed_body.append(visual)
        collision_cylinder(
            speed_body,
            f"{speed.lower()}_tire_collision",
            np.eye(4),
            DRIVE_WHEEL_RADIUS,
            DRIVE_WHEEL_WIDTH,
            1.20,
        )

        angle_transform = parse_pose(BODY_POSES[angle])
        speed_transform = parse_pose(BODY_POSES[speed])
        speed_relative = np.linalg.inv(angle_transform) @ speed_transform
        joint(
            model,
            f"{angle}_joint",
            "revolute",
            "baselink",
            angle,
            BODY_POSES[angle],
            "0 0 1",
            effort=80.0,
            velocity=STEER_JOINT_VELOCITY,
            damping=0.02,
            velocity_comment=(
                "转向轴速度上限，必须 >= OmniDrive 的 max_steer_velocity，\n"
                "               否则插件要的转向速率会被关节限位截掉。"
            ),
        )
        joint(
            model,
            f"{speed}_joint",
            "revolute",
            angle,
            speed,
            pose_text(speed_relative),
            "0 0 1",
            effort=45.0,
            velocity=WHEEL_JOINT_VELOCITY,
            damping=0.01,
            velocity_comment=(
                "必须 >= OmniDrive 的 max_wheel_velocity："
                f"{WHEEL_JOINT_VELOCITY:.0f} rad/s * {DRIVE_WHEEL_RADIUS} m = "
                f"{WHEEL_JOINT_VELOCITY * DRIVE_WHEEL_RADIUS:.1f} m/s"
            ),
        )


def add_omni_caster_sphere(
    model: ET.Element,
    grouped: dict[str, list[ET.Element]],
    caster: str,
) -> None:
    """低摩擦球体支撑：1 个 link + 1 个 revolute 关节 + 1 个球体碰撞。"""
    body = body_with_pose(model, caster)

    # 滚轮不再单独建 body，把它们的质量/惯量并进轮毂，整车质量和质心不变。
    hub_mass, hub_ixx, hub_iyy, hub_izz = LINK_INERTIA[caster]
    roller_mass = ROLLER_MASS * ROLLER_COUNT
    ring_r2 = ROLLER_RADIAL_OFFSET**2
    # 薄环绕直径的惯量是 m*R^2/2，绕轴向是 m*R^2；再叠加滚轮平面相对轮毂
    # 原点 ROLLER_Z 的平行轴项。
    inertial(
        body,
        hub_mass + roller_mass,
        hub_ixx + roller_mass * (ring_r2 / 2.0 + ROLLER_Z**2),
        hub_iyy + roller_mass * (ring_r2 / 2.0 + ROLLER_Z**2),
        hub_izz + roller_mass * ring_r2,
    )

    # 轮毂和 20 个滚轮的外观全部留在同一个 link 上（源模型里的位姿已经是
    # 轮毂坐标系），轮子整体照常随关节转动。
    for visual in grouped[caster]:
        body.append(visual)

    # 球心放在滚轮所在平面（沿轮轴方向偏移，不影响接触高度）。半径按
    # SUPPORT_SPHERE_RADIUS 反推，让支撑轮接触面比驱动轮接触面高
    # SUPPORT_CONTACT_CLEARANCE，驱动轮才不会卸载打滑。
    collision_sphere(
        body,
        f"{caster.lower()}_support_collision",
        f"0 0 {ROLLER_Z:.12g} 0 0 0",
        SUPPORT_SPHERE_RADIUS,
        SUPPORT_SPHERE_MU,
    )

    joint(
        model,
        f"{caster}_joint",
        "revolute",
        "baselink",
        caster,
        BODY_POSES[caster],
        "0 0 1",
        effort=1.0,
        velocity=100.0,
        damping=0.002,
    )


def add_omni_caster(
    model: ET.Element,
    grouped: dict[str, list[ET.Element]],
    caster: str,
    start_angle_deg: float,
    mode: str = SUPPORT_MODE,
) -> None:
    """被动支撑全向轮。

    ``mode="sphere"``：整个轮子（轮毂 + 20 个滚轮外观）合成一个 link，
    只保留绕轮轴的 revolute 关节和一个低摩擦球体碰撞。物理上等价于
    "理想全向支撑"：沿轮面方向滚动、横向几乎无阻力，但只需要 1 个 body、
    1 个关节、1 个接触点。
    """
    if mode == "sphere":
        add_omni_caster_sphere(model, grouped, caster)
        return
    if mode != "rollers":
        raise ValueError(f"unknown support wheel mode: {mode!r}")
    body = body_with_pose(model, caster)
    inertial(body, *LINK_INERTIA[caster])
    for visual in grouped[caster]:
        if "_roller_" not in visual.get("name", ""):
            body.append(visual)

    # A low-friction hub collider prevents the wheel from passing through thin
    # obstacles while keeping the outer roller ring responsible for support.
    collision_cylinder(
        body,
        f"{caster.lower()}_hub_collision",
        "0 0 0.0123913043478 -3.14159265359 0 3.14159265359",
        0.06046,
        0.015,
        0.8,
    )

    joint(
        model,
        f"{caster}_joint",
        "revolute",
        "baselink",
        caster,
        BODY_POSES[caster],
        "0 0 1",
        effort=1.0,
        velocity=100.0,
        damping=0.002,
    )

    roller_inertia = (
        0.5 * ROLLER_MASS * ROLLER_RADIUS**2,
        ROLLER_MASS * (3 * ROLLER_RADIUS**2 + ROLLER_LENGTH**2) / 12,
    )
    for roller_index in range(ROLLER_COUNT):
        angle = math.radians(start_angle_deg + roller_index * 18.0 * (
            1.0 if caster == "Omni_1" else -1.0
        ))
        radius_x = ROLLER_RADIAL_OFFSET * math.cos(angle)
        radius_y = ROLLER_RADIAL_OFFSET * math.sin(angle)
        tangent_x = -math.sin(angle)
        tangent_y = math.cos(angle)

        # Build the roller link frame with local +Z aligned to the passive
        # axle. The visual ring therefore rolls around its own local Z axis.
        z_axis = np.array([tangent_x, tangent_y, 0.0])
        helper = np.array([0.0, 0.0, 1.0])
        if abs(np.dot(z_axis, helper)) > 0.99:
            helper = np.array([1.0, 0.0, 0.0])
        x_axis = np.cross(helper, z_axis)
        x_axis /= np.linalg.norm(x_axis)
        y_axis = np.cross(z_axis, x_axis)
        rotation = np.column_stack((x_axis, y_axis, z_axis))
        transform = np.eye(4)
        transform[:3, :3] = rotation
        transform[:3, 3] = (radius_x, radius_y, ROLLER_Z)

        roller_name = f"{caster}_roller_{roller_index + 1}"
        roller = ET.SubElement(model, "link", {"name": roller_name})
        ET.SubElement(
            roller, "pose", {"relative_to": f"{roller_name}_joint"}
        ).text = "0 0 0 0 0 0"
        inertial(
            roller,
            ROLLER_MASS,
            roller_inertia[1],
            roller_inertia[1],
            roller_inertia[0],
        )
        visual_mesh(
            roller,
            f"{roller_name}_visual",
            "0 0 0.002 0 1.57079632679 0",
            "model://cod27_sentry/meshes/oring.stl",
            WHEEL_SCALE,
        )
        collision_cylinder(
            roller,
            f"{roller_name}_collision",
            np.eye(4),
            ROLLER_RADIUS,
            ROLLER_LENGTH,
            1.0,
        )
        joint(
            model,
            f"{roller_name}_joint",
            "revolute",
            caster,
            roller_name,
            pose_text(transform),
            "0 0 1",
            effort=1.0,
            velocity=100.0,
            damping=0.002,
        )


def add_plugin(model: ET.Element) -> None:
    for plugin in list(model.findall("plugin")):
        if plugin.get("filename") == "PointMassControl":
            model.remove(plugin)

    plugin = ET.SubElement(
        model,
        "plugin",
        {
            "filename": "OmniDrive",
            "name": "gz::sim::systems::OmniDrive",
        },
    )
    ET.SubElement(plugin, "topic").text = "/@ROBOT_NAME@/cmd_vel"
    for tag, value, comment in PLUGIN_TUNING:
        if comment:
            plugin.append(ET.Comment(f" {comment} "))
        ET.SubElement(plugin, tag).text = value
    for index in (1, 2):
        module = ET.SubElement(plugin, "module")
        ET.SubElement(module, "steer_joint").text = f"Angle_{index}_joint"
        ET.SubElement(module, "wheel_joint").text = f"Speed_{index}_joint"
        x, y = WHEEL_POSITIONS[f"Speed_{index}"]
        ET.SubElement(module, "wheel_position").text = f"{x:.12g} {y:.12g} 0"
        ET.SubElement(module, "wheel_radius").text = f"{DRIVE_WHEEL_RADIUS:.12g}"
        ET.SubElement(module, "steer_axis_sign").text = "1"
        ET.SubElement(module, "wheel_axis_sign").text = "1"


def apply_performance_overrides(path: Path) -> None:
    """把与轮组无关、但同样影响 RTF 的传感器降配写回生成结果。

    这些改动以前是直接手改生成出来的 xmacro，一旦重新生成就会丢失，
    所以固定在这里做。
    """
    text = path.read_text(encoding="utf-8")
    for old, new in SENSOR_TEXT_OVERRIDES:
        if old not in text:
            print(f"  warning: sensor override not found: {old!r}")
            continue
        text = text.replace(old, new)

    marker = f'<xmacro_block name="{CAMERA_BLOCK_NAME}"'
    lines = []
    for line in text.split("\n"):
        stripped = line.strip()
        if stripped.startswith(marker) and "<!--" not in stripped:
            indent = line[: len(line) - len(line.lstrip())]
            lines.append(f"{indent}<!-- {CAMERA_DISABLE_COMMENT} -->")
            lines.append(f"{indent}<!-- {stripped} -->")
        else:
            lines.append(line)
    path.write_text("\n".join(lines), encoding="utf-8")


def build(
    input_path: Path, output_path: Path, support_mode: str = SUPPORT_MODE
) -> None:
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    tree = ET.parse(input_path, parser)
    sdf = tree.getroot()
    model = sdf.find("model")
    if model is None:
        raise RuntimeError("Input XMacro has no model")
    base = model.find("link[@name='baselink']")
    if base is None:
        raise RuntimeError("Input XMacro has no baselink")

    remove_stale_comments(sdf)
    remove_previous_tf_links(model)
    prepare_base(base)

    body_transforms = {
        name: parse_pose(pose) for name, pose in BODY_POSES.items()
    }
    grouped = move_visuals(base, model, body_transforms)
    add_drive_modules(model, grouped)
    add_omni_caster(model, grouped, "Omni_1", 108.0, support_mode)
    add_omni_caster(model, grouped, "Omini_2", -18.0, support_mode)
    add_plugin(model)

    # Keep any unrelated comments and the xmacro includes, but make the
    # generated model self-describing.
    sdf.insert(
        0,
        ET.Comment(
            "Contact-driven cod27 model: steerable drive wheels plus two "
            f"passive omni casters ({support_mode} support)."
        ),
    )
    ET.indent(tree, space="  ")
    output_path.parent.mkdir(parents=True, exist_ok=True)
    tree.write(output_path, encoding="utf-8", xml_declaration=True)
    apply_performance_overrides(output_path)
    print(
        f"Generated {output_path}: 2 steerable wheels, "
        f"support={support_mode}, "
        f"{len(model.findall('link'))} links, {len(model.findall('joint'))} joints"
    )


def main() -> None:
    package_dir = Path(__file__).resolve().parents[1]
    default_input = (
        package_dir / "resource" / "xmacro" / "cod27_sentry.sdf.xmacro"
    )
    default_output = (
        package_dir / "resource" / "xmacro" / "cod27_sentry_omni.sdf.xmacro"
    )
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", type=Path, default=default_input)
    parser.add_argument("--output", type=Path, default=default_output)
    parser.add_argument(
        "--support",
        choices=("sphere", "rollers"),
        default=SUPPORT_MODE,
        help=(
            "被动支撑全向轮的建模方式：sphere=单球低摩擦支撑（默认，"
            "物理开销小、无滚轮抖动）；rollers=20 个独立滚轮（真实但很贵）"
        ),
    )
    args = parser.parse_args()
    build(args.input.resolve(), args.output.resolve(), args.support)


if __name__ == "__main__":
    main()
