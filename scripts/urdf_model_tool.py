#!/usr/bin/env python3
"""
URDF 机械臂模型终端工具

核心能力
1. 选择并解析 URDF，选择 base_link 与 tcp_link
2. 根据关节轴线几何关系自动生成传统 DH 参数
3. 将传统 DH 自动等价转换为 Craig 改进 DH
4. 使用随机关节样本分别执行 URDF FK 与 DH/MDH FK，统计位置和姿态误差
5. 可选使用数值 IK 对 URDF 与 DH/MDH 后端进行交叉验证
6. 配置关节—执行器 Transmission 与外部 base/tool 附加变换
7. 导出带有机读 JSON 的 v3 TXT 报告，回读后复算原始链
8. 导出标准 DH、Craig MDH 或原生链的 v4 MCU 模型包，内含 C99 源码和验证向量

依赖
- numpy：模型解析、自动 DH 生成与 FK 验证必需
- scipy：仅 IK 验证必需

安装
    python3 -m venv .venv --prompt urdf_to_dh
    python3 -m pip install numpy scipy

说明
- 本工具不会修改原始 URDF
- 非交互导出示例
    python3 scripts/urdf_model_tool.py --urdf urdf/dm_arm.urdf --base base_link --tip link_tcp --convention standard --export-mcu arm.zip
- DH 建系不唯一，脚本生成的是一组与所选 URDF 串联链运动学等价的参数
- 自动生成后必须通过 FK 随机采样验证，真机执行器方向仍需低速单关节点动确认
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import random
import re
import sys
import tempfile
import xml.etree.ElementTree as ET
from dataclasses import asdict, dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any, Callable, Dict, Iterable, List, Optional, Sequence, Tuple

try:
    import numpy as np
except ImportError:  # 允许先查看菜单，但自动生成/验证会给出明确提示
    np = None  # type: ignore[assignment]

try:
    from scipy.optimize import least_squares
    from scipy.spatial.transform import Rotation
except ImportError:
    least_squares = None  # type: ignore[assignment]
    Rotation = None  # type: ignore[assignment]

Vec3 = Tuple[float, float, float]
Matrix4 = List[List[float]]
EPS = 1e-10
TWO_PI = 2.0 * math.pi
SUPPORTED_ACTIVE_JOINT_TYPES = {"revolute", "continuous", "prismatic"}
ERROR_PREFIX = "错误:"
WARNING_PREFIX = "警告:"
REPORT_JSON_BEGIN = "[机读配置 JSON 开始]"
REPORT_JSON_END = "[机读配置 JSON 结束]"

JOINT_TYPE_ZH = {
    "revolute": "旋转关节",
    "continuous": "连续旋转关节",
    "prismatic": "移动关节",
    "fixed": "固定关节",
    "floating": "浮动关节",
    "planar": "平面关节",
}


class ToolError(RuntimeError):
    """可直接显示给用户的工具错误"""


@dataclass
class JointLimit:
    lower: Optional[float] = None
    upper: Optional[float] = None
    effort: Optional[float] = None
    velocity: Optional[float] = None


@dataclass
class UrdfJoint:
    name: str
    joint_type: str
    parent: str
    child: str
    origin_xyz: Vec3 = (0.0, 0.0, 0.0)
    origin_rpy: Vec3 = (0.0, 0.0, 0.0)
    axis: Vec3 = (1.0, 0.0, 0.0)
    limit: JointLimit = field(default_factory=JointLimit)
    mimic: Optional[Dict[str, Any]] = None
    mimic_error: Optional[str] = None


@dataclass
class UrdfModel:
    path: Path
    robot_name: str
    links: List[str]
    joints: List[UrdfJoint]
    source_sha256: str = ""
    geometry: List[Dict[str, Any]] = field(default_factory=list)


@dataclass
class DhEntry:
    joint_name: str
    joint_type: str
    theta: float = 0.0
    d: float = 0.0
    a: float = 0.0
    alpha: float = 0.0
    q_offset: float = 0.0
    dh_sign: float = 1.0
    q_min: Optional[float] = None
    q_max: Optional[float] = None


@dataclass
class DhModel:
    convention: str
    entries: List[DhEntry]
    model_base_transform: Matrix4
    model_tool_transform: Matrix4
    source: str = "AUTO_GEOMETRIC"
    generated_at: str = ""
    note: str = ""


@dataclass
class NativeEntry:
    joint_name: str
    joint_type: str
    origin: Matrix4
    axis: Vec3
    q_min: Optional[float] = None
    q_max: Optional[float] = None


@dataclass
class NativeModel:
    entries: List[NativeEntry]
    model_base_transform: Matrix4
    model_tool_transform: Matrix4
    convention: str = "native"


@dataclass
class TransmissionEntry:
    joint_name: str
    joint_index: int
    actuator_slot: int
    actuator_id: int
    direction: float = 1.0
    reduction: float = 1.0
    joint_zero: float = 0.0
    actuator_zero: float = 0.0
    joint_min: Optional[float] = None
    joint_max: Optional[float] = None
    actuator_min: float = 0.0
    actuator_max: float = TWO_PI
    actuator_unit: str = "rad"
    wrap: str = ""


@dataclass
class FkValidationResult:
    convention: str
    sample_count: int
    seed: int
    max_position_error_m: float
    mean_position_error_m: float
    rms_position_error_m: float
    max_rotation_error_rad: float
    mean_rotation_error_rad: float
    rms_rotation_error_rad: float
    position_tolerance_m: float
    rotation_tolerance_rad: float
    passed: bool
    validated_at: str
    max_position_q: List[float] = field(default_factory=list)
    max_rotation_q: List[float] = field(default_factory=list)
    boundary_count: int = 0
    revision: int = 0
    source_sha256: str = ""


@dataclass
class IkBackendResult:
    backend: str
    sample_count: int
    success_count: int
    success_rate: float
    max_position_residual_m: float
    mean_position_residual_m: float
    max_rotation_residual_rad: float
    mean_rotation_residual_rad: float


@dataclass
class IkValidationResult:
    sample_count: int
    seed: int
    position_tolerance_m: float
    rotation_tolerance_rad: float
    backend_results: List[IkBackendResult]
    note: str
    validated_at: str


@dataclass
class Session:
    model: Optional[UrdfModel] = None
    base_link: Optional[str] = None
    tcp_link: Optional[str] = None
    chain: List[UrdfJoint] = field(default_factory=list)
    dh_models: Dict[str, DhModel] = field(default_factory=dict)
    transmission: List[TransmissionEntry] = field(default_factory=list)
    external_base_transform: Matrix4 = field(default_factory=lambda: identity4())
    external_tool_transform: Matrix4 = field(default_factory=lambda: identity4())
    fk_results: Dict[str, FkValidationResult] = field(default_factory=dict)
    ik_result: Optional[IkValidationResult] = None
    loaded_report_path: Optional[Path] = None
    revision: int = 0

    @property
    def active_joints(self) -> List[UrdfJoint]:
        return [j for j in self.chain if j.joint_type in SUPPORTED_ACTIVE_JOINT_TYPES]

    def clear_chain_dependent_config(self) -> None:
        self.revision += 1
        self.base_link = self.tcp_link = None
        self.external_base_transform = identity4()
        self.external_tool_transform = identity4()
        self.chain.clear()
        self.dh_models.clear()
        self.transmission.clear()
        self.fk_results.clear()
        self.ik_result = None
        self.loaded_report_path = None


# ========================= 通用数学 =========================


def require_numpy() -> Any:
    if np is None:
        raise ToolError("该功能需要 numpy，请执行: python3 -m pip install numpy scipy")
    return np


def require_scipy() -> None:
    if least_squares is None or Rotation is None:
        raise ToolError("IK 验证需要 scipy，请执行: python3 -m pip install scipy")


def identity4() -> Matrix4:
    return [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def as_np_matrix(matrix: Matrix4) -> Any:
    npl = require_numpy()
    try:
        array = npl.asarray(matrix, dtype=float)
    except (ValueError, TypeError, OverflowError) as exc:
        raise ToolError("齐次变换矩阵应为数值矩阵") from exc
    if array.shape != (4, 4) or not npl.isfinite(array).all():
        raise ToolError("齐次变换必须为有限的 4x4 矩阵")
    return array


def as_rigid_transform(matrix: Matrix4) -> Any:
    npl = require_numpy()
    array = as_np_matrix(matrix)
    rotation = array[:3, :3]
    if not npl.allclose(array[3], [0, 0, 0, 1], atol=1e-9, rtol=0):
        raise ToolError("齐次变换末行应为 0 0 0 1")
    if not npl.allclose(rotation.T @ rotation, npl.eye(3), atol=1e-9, rtol=0):
        raise ToolError("旋转矩阵不正交")
    if npl.linalg.det(rotation) <= 0:
        raise ToolError("旋转矩阵须为右手系，不能包含反射")
    return array


def as_matrix4(matrix: Any) -> Matrix4:
    return [[float(v) for v in row] for row in matrix.tolist()]


def invert_transform(t: Any) -> Any:
    npl = require_numpy()
    result = npl.eye(4)
    result[:3, :3] = t[:3, :3].T
    result[:3, 3] = -t[:3, :3].T @ t[:3, 3]
    return result


def rpy_xyz_transform(xyz: Vec3, rpy: Vec3) -> Any:
    npl = require_numpy()
    x, y, z = xyz
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    t = npl.eye(4)
    t[:3, :3] = npl.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=float,
    )
    t[:3, 3] = [x, y, z]
    return t


def rotation_axis_transform(axis: Vec3, angle: float) -> Any:
    npl = require_numpy()
    axis_array = npl.asarray(axis, dtype=float)
    norm = float(npl.linalg.norm(axis_array))
    if norm <= EPS:
        raise ToolError("旋转关节 axis 为零向量")
    x, y, z = axis_array / norm
    c, s = math.cos(angle), math.sin(angle)
    one_c = 1.0 - c
    t = npl.eye(4)
    t[:3, :3] = npl.array(
        [
            [c + x * x * one_c, x * y * one_c - z * s, x * z * one_c + y * s],
            [y * x * one_c + z * s, c + y * y * one_c, y * z * one_c - x * s],
            [z * x * one_c - y * s, z * y * one_c + x * s, c + z * z * one_c],
        ],
        dtype=float,
    )
    return t


def translation_axis_transform(axis: Vec3, distance: float) -> Any:
    npl = require_numpy()
    axis_array = npl.asarray(axis, dtype=float)
    norm = float(npl.linalg.norm(axis_array))
    if norm <= EPS:
        raise ToolError("移动关节 axis 为零向量")
    t = npl.eye(4)
    t[:3, 3] = axis_array / norm * distance
    return t


def tx(value: float) -> Any:
    npl = require_numpy()
    t = npl.eye(4)
    t[0, 3] = value
    return t


def tz(value: float) -> Any:
    npl = require_numpy()
    t = npl.eye(4)
    t[2, 3] = value
    return t


def rx(value: float) -> Any:
    npl = require_numpy()
    c, s = math.cos(value), math.sin(value)
    t = npl.eye(4)
    t[:3, :3] = [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]
    return t


def rz(value: float) -> Any:
    npl = require_numpy()
    c, s = math.cos(value), math.sin(value)
    t = npl.eye(4)
    t[:3, :3] = [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
    return t


def normalize_vector(vector: Any) -> Any:
    npl = require_numpy()
    vector = npl.asarray(vector, dtype=float)
    norm = float(npl.linalg.norm(vector))
    if norm <= EPS:
        raise ToolError("无法归一化零向量")
    return vector / norm


def arbitrary_perpendicular(axis: Any) -> Any:
    npl = require_numpy()
    axis = normalize_vector(axis)
    reference = npl.array([1.0, 0.0, 0.0])
    if abs(float(axis @ reference)) > 0.9:
        reference = npl.array([0.0, 1.0, 0.0])
    return normalize_vector(npl.cross(reference, axis))


def make_frame(origin: Any, x_axis: Any, z_axis: Any) -> Any:
    npl = require_numpy()
    z_axis = normalize_vector(z_axis)
    x_axis = npl.asarray(x_axis, dtype=float)
    x_axis = x_axis - z_axis * float(z_axis @ x_axis)
    if float(npl.linalg.norm(x_axis)) <= EPS:
        x_axis = arbitrary_perpendicular(z_axis)
    x_axis = normalize_vector(x_axis)
    y_axis = normalize_vector(npl.cross(z_axis, x_axis))
    x_axis = normalize_vector(npl.cross(y_axis, z_axis))
    frame = npl.eye(4)
    frame[:3, 0] = x_axis
    frame[:3, 1] = y_axis
    frame[:3, 2] = z_axis
    frame[:3, 3] = npl.asarray(origin, dtype=float)
    return frame


def rotation_error_rad(reference: Any, candidate: Any) -> float:
    relative = reference[:3, :3].T @ candidate[:3, :3]
    cosine = (float(np.trace(relative)) - 1.0) * 0.5  # type: ignore[union-attr]
    cosine = min(1.0, max(-1.0, cosine))
    skew_vector = np.array(  # type: ignore[union-attr]
        [
            float(relative[2, 1] - relative[1, 2]),
            float(relative[0, 2] - relative[2, 0]),
            float(relative[1, 0] - relative[0, 1]),
        ]
    )
    sine = 0.5 * float(np.linalg.norm(skew_vector))  # type: ignore[union-attr]
    return math.atan2(sine, cosine)


def format_float(value: Optional[float], digits: int = 12) -> str:
    if value is None:
        return "不适用"
    if abs(value) < 5e-15:
        value = 0.0
    return f"{value:.{digits}g}"


def format_vec(values: Sequence[float]) -> str:
    return "[" + ", ".join(format_float(float(v)) for v in values) + "]"


def format_matrix(matrix: Matrix4) -> str:
    return "\n".join(
        "  [" + ", ".join(format_float(v) for v in row) + "]" for row in matrix
    )


def format_angle(value: Optional[float]) -> str:
    if value is None:
        return "不适用"
    return f"{format_float(value)} rad（{format_float(math.degrees(value), 10)}°）"


def joint_type_display(joint_type: str) -> str:
    return f"{joint_type}（{JOINT_TYPE_ZH.get(joint_type, '未知类型')}）"


# ========================= URDF 解析与 FK =========================


def strip_namespace(tag: str) -> str:
    return tag.split("}", 1)[-1]


def child_by_tag(element: ET.Element, tag: str) -> Optional[ET.Element]:
    for child in element:
        if strip_namespace(child.tag) == tag:
            return child
    return None


def parse_float(text: Optional[str], field_name: str) -> Optional[float]:
    if text is None or not text.strip():
        return None
    try:
        value = float(text)
    except ValueError as exc:
        raise ToolError(f"字段 {field_name} 不是有效浮点数: {text}") from exc
    if not math.isfinite(value):
        raise ToolError(f"字段 {field_name} 不是有限数: {text}")
    return value


def parse_vector(text: Optional[str], default: Vec3, field_name: str) -> Vec3:
    if text is None or not text.strip():
        return default
    parts = text.replace(",", " ").split()
    if len(parts) != 3:
        raise ToolError(f"字段 {field_name} 应包含 3 个数，实际为: {text}")
    values = [parse_float(part, field_name) for part in parts]
    if any(value is None for value in values):
        raise ToolError(f"字段 {field_name} 存在空值")
    return float(values[0]), float(values[1]), float(values[2])  # type: ignore[arg-type]


def parse_origin(element: ET.Element, name: str) -> Tuple[Vec3, Vec3]:
    origin = child_by_tag(element, "origin")
    attr = origin.attrib if origin is not None else {}
    return (
        parse_vector(attr.get("xyz"), (0.0, 0.0, 0.0), f"{name}.origin.xyz"),
        parse_vector(attr.get("rpy"), (0.0, 0.0, 0.0), f"{name}.origin.rpy"),
    )


def parse_material(element: ET.Element) -> Dict[str, Any]:
    result: Dict[str, Any] = {"material": element.get("name", "")}
    color = child_by_tag(element, "color")
    if color is not None:
        parts = color.get("rgba", "").split()
        rgba = [parse_float(part, "material.rgba") for part in parts]
        if len(rgba) != 4 or any(x is None or x < 0 or x > 1 for x in rgba):
            raise ToolError(f"材质 {result['material']} 的 rgba 应为 4 个 0 至 1 之间的数")
        result["rgba"] = rgba
    texture = child_by_tag(element, "texture")
    if texture is not None:
        result["texture"] = texture.get("filename", "")
    return result


def parse_geometry(
    link: ET.Element, materials: Dict[str, Dict[str, Any]]
) -> Iterable[Dict[str, Any]]:
    name = link.attrib["name"]
    for item in link:
        layer = strip_namespace(item.tag)
        if layer not in {"visual", "collision"}:
            continue
        group = child_by_tag(item, "geometry")
        if group is None or len(group) != 1:
            raise ToolError(f"{name}.{layer} 应包含一个 geometry 形状")
        shape = group[0]
        kind = strip_namespace(shape.tag)
        prefix = f"{name}.{layer}.{kind}"
        record: Dict[str, Any] = {
            "link": name, "layer": layer, "type": kind, "name": item.get("name", ""),
            "origin": as_matrix4(rpy_xyz_transform(*parse_origin(item, prefix))),
            "rgba": None,
        }
        material = child_by_tag(item, "material")
        if material is not None:
            record.update(materials.get(material.get("name", ""), {}))
            record.update(parse_material(material))
        if kind == "mesh":
            record["filename"] = shape.get("filename", "")
            record["scale"] = parse_vector(shape.get("scale"), (1.0, 1.0, 1.0), prefix)
        elif kind == "box":
            size = parse_vector(shape.get("size"), (0.0, 0.0, 0.0), prefix)
            if min(size) <= 0:
                raise ToolError(f"{prefix}.size 应为正数")
            record["size"] = size
        elif kind in {"sphere", "cylinder"}:
            for attr in (["radius"] if kind == "sphere" else ["radius", "length"]):
                value = parse_float(shape.get(attr), f"{prefix}.{attr}")
                if value is None or value <= 0:
                    raise ToolError(f"{prefix}.{attr} 应为正数")
                record[attr] = value
        yield record


def parse_joint(element: ET.Element) -> UrdfJoint:
    name = element.get("name", "")
    kind = element.get("type", "")
    if not name.strip():
        raise ToolError("发现缺少 name 的 joint")
    if kind not in JOINT_TYPE_ZH:
        raise ToolError(f"关节 {name} 的类型无效: {kind}")
    parent = child_by_tag(element, "parent")
    child = child_by_tag(element, "child")
    if parent is None or child is None or not parent.get("link") or not child.get("link"):
        raise ToolError(f"关节 {name} 缺少 parent 或 child 的 link")
    xyz, rpy = parse_origin(element, name)
    axis_element = child_by_tag(element, "axis")
    axis = parse_vector(
        axis_element.get("xyz") if axis_element is not None else None,
        (1.0, 0.0, 0.0), f"{name}.axis",
    )
    if kind in SUPPORTED_ACTIVE_JOINT_TYPES:
        norm = math.hypot(*axis)
        if not math.isfinite(norm) or norm <= EPS or norm > math.sqrt(sys.float_info.max):
            raise ToolError(f"关节 {name} 的 axis 为零或超出数值范围")
    bound = child_by_tag(element, "limit")
    limit = JointLimit()
    if bound is not None:
        limit = JointLimit(**{
            key: parse_float(bound.get(key), f"{name}.limit.{key}")
            for key in ("lower", "upper", "effort", "velocity")
        })
        if kind == "continuous":
            # 部分导出器写入上下限均为零的占位值，连续轴没有位置限位
            limit.lower = limit.upper = None
        if limit.lower is not None and limit.upper is not None and limit.lower > limit.upper:
            raise ToolError(f"关节 {name} 的 limit.lower 大于 upper")
        if any(x is not None and x < 0 for x in (limit.effort, limit.velocity)):
            raise ToolError(f"关节 {name} 的 effort 和 velocity 不能为负数")
    result = UrdfJoint(name, kind, parent.attrib["link"], child.attrib["link"],
                       xyz, rpy, axis, limit)
    mimic = child_by_tag(element, "mimic")
    if mimic is not None:
        result.mimic = {"joint": mimic.get("joint", "")}
        for key, default in (("multiplier", "1"), ("offset", "0")):
            value = parse_float(mimic.get(key, default), f"{name}.mimic.{key}")
            if value is None:
                raise ToolError(f"关节 {name} 的 mimic.{key} 为空")
            result.mimic[key] = value
    return result


def validate_tree(model: UrdfModel) -> None:
    links = set(model.links)
    parents: Dict[str, UrdfJoint] = {}
    by_name: Dict[str, UrdfJoint] = {}
    for joint in model.joints:
        if joint.name in by_name:
            raise ToolError(f"URDF 中存在重复关节 {joint.name}")
        by_name[joint.name] = joint
        for link in (joint.parent, joint.child):
            if link not in links:
                raise ToolError(f"关节 {joint.name} 引用不存在的 link {link}")
        if joint.child in parents:
            raise ToolError(f"link {joint.child} 同时由 {parents[joint.child].name} 和 {joint.name} 连接")
        parents[joint.child] = joint

    visited = set()
    for link in model.links:
        path = set()
        while link in parents and link not in visited:
            if link in path:
                raise ToolError(f"关节 {parents[link].name} 连接的 link {link} 存在环")
            path.add(link)
            link = parents[link].parent
        visited.update(path)
    roots = root_links(model)
    if len(roots) != 1:
        raise ToolError(f"URDF 应只有一个根节点，当前为 {', '.join(roots)}")

    # 从动关系独立于关节树，只隔离受影响的分支
    checked = set()
    for joint in model.joints:
        dependencies: Dict[str, UrdfJoint] = {}
        current = joint
        error = None
        while current.mimic is not None:
            if current.name in checked:
                error = current.mimic_error
                break
            if current.name in dependencies:
                error = f"关节 {current.name} 的 mimic 依赖成环"
                break
            dependencies[current.name] = current
            source = current.mimic["joint"]
            if source not in by_name:
                error = f"关节 {current.name} 的 mimic 依赖不存在: {source}"
                break
            if (current.joint_type not in SUPPORTED_ACTIVE_JOINT_TYPES
                    or by_name[source].joint_type not in SUPPORTED_ACTIVE_JOINT_TYPES):
                error = f"关节 {current.name} 与 {source} 的 mimic 需要单轴关节"
                break
            current = by_name[source]
        for dependent in dependencies.values():
            dependent.mimic_error = error
        checked.update(dependencies)


def parse_urdf_bytes(path: Path, data: bytes) -> UrdfModel:
    try:
        root = ET.fromstring(data)
    except (ET.ParseError, LookupError, ValueError) as exc:
        raise ToolError(f"URDF XML 解析失败: {exc}") from exc
    if strip_namespace(root.tag) != "robot":
        raise ToolError("URDF 根节点不是 <robot>")
    materials = {
        item.attrib["name"]: parse_material(item)
        for item in root if strip_namespace(item.tag) == "material" and item.get("name")
    }
    model = UrdfModel(path.resolve(), root.get("name", path.stem), [], [],
                      hashlib.sha256(data).hexdigest())
    seen = set()
    for element in root:
        tag = strip_namespace(element.tag)
        if tag == "link":
            name = element.get("name", "")
            if not name.strip():
                raise ToolError("发现缺少 name 的 link")
            if name in seen:
                raise ToolError(f"URDF 中存在重复 link {name}")
            seen.add(name)
            model.links.append(name)
            model.geometry.extend(parse_geometry(element, materials))
        elif tag == "joint":
            model.joints.append(parse_joint(element))
    if not model.links or not model.joints:
        raise ToolError("URDF 至少需要一个 link 和一个 joint")
    validate_tree(model)
    return model


def parse_urdf(path: Path) -> UrdfModel:
    try:
        return parse_urdf_bytes(path, path.read_bytes())
    except OSError as exc:
        raise ToolError(f"无法读取 URDF 文件 {path}: {exc}") from exc


def ensure_source_unchanged(model: UrdfModel) -> None:
    try:
        current = sha256_file(model.path)
    except OSError as exc:
        raise ToolError(f"无法复核 URDF 源文件，请重新加载: {exc}") from exc
    if model.source_sha256 != current:
        raise ToolError("URDF 源文件已经变化，请重新加载并验证")


def root_links(model: UrdfModel) -> List[str]:
    children = {joint.child for joint in model.joints}
    return [link for link in model.links if link not in children]


def leaf_links(model: UrdfModel) -> List[str]:
    parents = {joint.parent for joint in model.joints}
    return [link for link in model.links if link not in parents]


def find_joint_chain(
    model: UrdfModel, base_link: str, tcp_link: str
) -> List[UrdfJoint]:
    if base_link not in model.links:
        raise ToolError(f"base_link 不存在: {base_link}")
    if tcp_link not in model.links:
        raise ToolError(f"tcp_link 不存在: {tcp_link}")
    if base_link == tcp_link:
        raise ToolError("base_link 与 tcp_link 不能相同")

    incoming = {joint.child: joint for joint in model.joints}
    chain = []
    link = tcp_link
    while link != base_link:
        if len(chain) >= len(incoming) or link not in incoming:
            raise ToolError(f"无法找到 {base_link} -> {tcp_link} 的关节链")
        joint = incoming[link]
        chain.append(joint)
        link = joint.parent
    chain.reverse()
    for joint in chain:
        if joint.mimic_error:
            raise ToolError(joint.mimic_error)
        if joint.mimic is not None:
            raise ToolError(
                f"关节 {joint.name} 通过 mimic 依赖 {joint.mimic['joint']}，不能作为独立轴导出"
            )
        if joint.joint_type != "fixed" and joint.joint_type not in SUPPORTED_ACTIVE_JOINT_TYPES:
            raise ToolError(f"关节 {joint.name} 为 {joint.joint_type}，不能导出为单轴")
    return chain


def select_chain(session: Session, base_link: str, tcp_link: str) -> None:
    chain = find_joint_chain(ensure_model(session), base_link, tcp_link)
    session.clear_chain_dependent_config()
    session.base_link = base_link
    session.tcp_link = tcp_link
    session.chain = chain


def urdf_fk(chain: Sequence[UrdfJoint], q_values: Sequence[float]) -> Any:
    npl = require_numpy()
    active_count = sum(j.joint_type in SUPPORTED_ACTIVE_JOINT_TYPES for j in chain)
    if len(q_values) != active_count:
        raise ToolError(f"URDF FK 输入维度应为 {active_count}，实际为 {len(q_values)}")
    t = npl.eye(4)
    q_index = 0
    for joint in chain:
        t = t @ rpy_xyz_transform(joint.origin_xyz, joint.origin_rpy)
        if joint.joint_type in {"revolute", "continuous"}:
            t = t @ rotation_axis_transform(joint.axis, float(q_values[q_index]))
            q_index += 1
        elif joint.joint_type == "prismatic":
            t = t @ translation_axis_transform(joint.axis, float(q_values[q_index]))
            q_index += 1
        elif joint.joint_type == "fixed":
            continue
        else:
            raise ToolError(f"暂不支持关节类型 {joint.joint_type}: {joint.name}")
    return t


def compute_zero_records(
    chain: Sequence[UrdfJoint],
) -> List[Tuple[UrdfJoint, Any, Any, Optional[Any]]]:
    npl = require_numpy()
    records: List[Tuple[UrdfJoint, Any, Any, Optional[Any]]] = []
    cumulative = npl.eye(4)
    for joint in chain:
        cumulative = cumulative @ rpy_xyz_transform(joint.origin_xyz, joint.origin_rpy)
        point = cumulative[:3, 3].copy()
        axis_base: Optional[Any] = None
        if joint.joint_type in SUPPORTED_ACTIVE_JOINT_TYPES:
            axis_base = normalize_vector(
                cumulative[:3, :3] @ npl.asarray(joint.axis, dtype=float)
            )
        records.append((joint, cumulative.copy(), point, axis_base))
    return records


def active_axis_records(
    chain: Sequence[UrdfJoint],
) -> Tuple[List[UrdfJoint], List[Any], List[Any], Any]:
    records = compute_zero_records(chain)
    active: List[UrdfJoint] = []
    points: List[Any] = []
    axes: List[Any] = []
    for joint, _, point, axis in records:
        if joint.joint_type in SUPPORTED_ACTIVE_JOINT_TYPES:
            active.append(joint)
            points.append(point)
            if axis is None:
                raise ToolError(f"关节 {joint.name} 缺少有效轴")
            axes.append(axis)
    zero_tcp = urdf_fk(chain, [0.0] * len(active))
    return active, points, axes, zero_tcp


def generate_native_model(session: Session) -> NativeModel:
    """保持各轴在关节局部坐标系中的定义，按路径顺序折叠固定变换"""
    npl = require_numpy()
    pending = npl.eye(4)
    entries: List[NativeEntry] = []
    for joint in ensure_chain(session):
        pending = pending @ rpy_xyz_transform(joint.origin_xyz, joint.origin_rpy)
        if joint.joint_type == "fixed":
            continue
        if joint.mimic or joint.joint_type not in SUPPORTED_ACTIVE_JOINT_TYPES:
            raise ToolError(f"关节 {joint.name} 不能作为独立单轴")
        entries.append(NativeEntry(
            joint_name=joint.name,
            joint_type=joint.joint_type,
            origin=as_matrix4(pending),
            axis=tuple(normalize_vector(joint.axis).tolist()),
            q_min=joint.limit.lower,
            q_max=joint.limit.upper,
        ))
        pending = npl.eye(4)
    if not entries:
        raise ToolError("当前链没有主动关节")
    return NativeModel(entries, identity4(), as_matrix4(pending))


def native_fk(model: NativeModel, q_values: Sequence[float]) -> Any:
    if len(q_values) != len(model.entries):
        raise ToolError(f"原生 FK 输入维度应为 {len(model.entries)}，实际为 {len(q_values)}")
    t = as_np_matrix(model.model_base_transform)
    for entry, q in zip(model.entries, q_values):
        if entry.joint_type == "prismatic":
            motion = translation_axis_transform(entry.axis, float(q))
        elif entry.joint_type in {"revolute", "continuous"}:
            motion = rotation_axis_transform(entry.axis, float(q))
        else:
            raise ToolError(f"原生 FK 不支持关节类型 {entry.joint_type}")
        t = t @ as_np_matrix(entry.origin) @ motion
    return t @ as_np_matrix(model.model_tool_transform)


# ========================= 自动 DH/MDH 生成 =========================


def common_normal_frame(
    p_first: Any,
    z_first: Any,
    p_second: Any,
    z_second: Any,
    fallback_x: Optional[Any],
) -> Tuple[Any, Any]:
    """返回位于第二根轴上的 frame 原点，以及从第一根轴指向第二根轴的 x 轴"""
    npl = require_numpy()
    u = normalize_vector(z_first)
    v = normalize_vector(z_second)
    p = npl.asarray(p_first, dtype=float)
    q = npl.asarray(p_second, dtype=float)
    delta = q - p
    cross = npl.cross(u, v)
    sine = float(npl.linalg.norm(cross))
    precision = npl.finfo(float).eps
    if sine <= 64 * precision:
        # 平行或反平行时取第二轴的原点，共轴时延用上一帧的横轴
        normal = delta - u * float(delta @ u)
        if npl.linalg.norm(normal) <= EPS and fallback_x is not None:
            normal = npl.asarray(fallback_x, dtype=float) - v * float(v @ fallback_x)
        if npl.linalg.norm(normal) <= EPS:
            normal = arbitrary_perpendicular(v)
        return q.copy(), normalize_vector(normal)

    # 直接求两个方向向量组成的 3x2 系统，避免正规方程使条件数平方
    basis = npl.column_stack((u, -v))
    try:
        condition = float(npl.linalg.cond(basis))
        distance, _, rank, _ = npl.linalg.lstsq(basis, delta, rcond=None)
    except npl.linalg.LinAlgError as exc:
        raise ToolError("公法线求解失败，请改用原生链") from exc
    normal = cross / sine
    separation = float(delta @ normal)
    if separation < -EPS:
        normal = -normal
    residual = float(npl.linalg.norm(basis @ distance + cross / sine * separation - delta))
    if (rank < 2 or not npl.isfinite(distance).all() or not math.isfinite(residual)
            or residual > 1e-7 or condition * precision > 1e-7):
        raise ToolError(
            f"公法线病态，条件数 {condition:.3e}，重建残差 {residual:.3e} m，请改用原生链"
        )
    return q + distance[1] * v, normal


def extract_standard_dh(relative: Any) -> Tuple[float, float, float, float]:
    theta = math.atan2(float(relative[1, 0]), float(relative[0, 0]))
    alpha = math.atan2(float(relative[2, 1]), float(relative[2, 2]))
    d_value = float(relative[2, 3])
    a_value = math.cos(theta) * float(relative[0, 3]) + math.sin(theta) * float(
        relative[1, 3]
    )
    structure_error = max(
        abs(float(relative[2, 0])),
        abs(
            -math.sin(theta) * float(relative[0, 3])
            + math.cos(theta) * float(relative[1, 3])
        ),
    )
    rebuilt = rz(theta) @ tz(d_value) @ tx(a_value) @ rx(alpha)
    residual = float(require_numpy().abs(rebuilt - relative).max())
    if not math.isfinite(residual) or max(structure_error, residual) > 1e-7:
        raise ToolError(f"DH frame 构造失败，重建残差={residual:.3e}")
    return theta, d_value, a_value, alpha


def generate_standard_dh(session: Session) -> DhModel:
    ensure_chain(session)
    active, points, axes, zero_tcp = active_axis_records(session.chain)
    if not active:
        raise ToolError("当前链没有主动关节")
    npl = require_numpy()
    dof = len(active)
    frames: List[Optional[Any]] = [None] * (dof + 1)
    previous_x: Optional[Any] = None

    diagnostics = []
    for index in range(1, dof):
        pair = f"{active[index - 1].name} / {active[index].name}"
        try:
            origin, x_axis = common_normal_frame(
                points[index - 1], axes[index - 1], points[index], axes[index], previous_x
            )
        except ToolError as exc:
            raise ToolError(f"{pair} 建系失败: {exc}") from exc
        # 远离实际机械臂的 DH 帧会放大单精度舍入误差
        offset = float(npl.linalg.norm(origin - points[index]))
        scale = float(npl.linalg.norm(points[index] - points[index - 1]))
        if offset * math.sqrt(npl.finfo(npl.float32).eps) > max(scale, EPS):
            diagnostics.append(
                f"{pair} 近似平行，公法线偏移 {offset:.4g} m，"
                f"float32 舍入尺度约 {offset * npl.finfo(npl.float32).eps:.3g} m，推荐原生链"
            )
        frames[index] = make_frame(origin, x_axis, axes[index])
        previous_x = frames[index][:3, 0].copy()

    if dof == 1:
        first_x = arbitrary_perpendicular(axes[0])
    else:
        assert frames[1] is not None
        first_x = frames[1][:3, 0]
    frames[0] = make_frame(points[0], first_x, axes[0])

    if dof == 1:
        frames[1] = frames[0].copy()
    else:
        assert frames[dof - 1] is not None
        frames[dof] = frames[dof - 1].copy()

    entries: List[DhEntry] = []
    for index, joint in enumerate(active, start=1):
        previous_frame = frames[index - 1]
        current_frame = frames[index]
        assert previous_frame is not None and current_frame is not None
        relative = invert_transform(previous_frame) @ current_frame
        try:
            theta, d_value, a_value, alpha = extract_standard_dh(relative)
        except ToolError as exc:
            following = active[index].name if index < dof else session.tcp_link
            raise ToolError(f"{joint.name} / {following}: {exc}") from exc
        entries.append(
            DhEntry(
                joint_name=joint.name,
                joint_type=joint.joint_type,
                theta=theta,
                d=d_value,
                a=a_value,
                alpha=alpha,
                q_offset=0.0,
                dh_sign=1.0,
                q_min=joint.limit.lower,
                q_max=joint.limit.upper,
            )
        )

    first_frame = frames[0]
    final_frame = frames[dof]
    assert first_frame is not None and final_frame is not None
    tool = invert_transform(final_frame) @ zero_tcp
    return DhModel(
        convention="standard",
        entries=entries,
        model_base_transform=as_matrix4(first_frame),
        model_tool_transform=as_matrix4(tool),
        source="AUTO_GEOMETRIC",
        generated_at=datetime.now().astimezone().isoformat(timespec="seconds"),
        note=(
            "由相邻 URDF 关节轴的公法线自动建立传统 DH frame，"
            "dh_sign=+1，因为各 DH 关节轴按 URDF axis 正方向建立"
            + "".join(f"，{message}" for message in diagnostics)
        ),
    )


def convert_standard_to_modified(standard: DhModel) -> DhModel:
    if standard.convention != "standard":
        raise ToolError("只能从传统 DH 模型转换为改进 DH")
    if not standard.entries:
        raise ToolError("传统 DH 表为空")
    entries: List[DhEntry] = []
    for index, current in enumerate(standard.entries):
        previous_a = 0.0 if index == 0 else standard.entries[index - 1].a
        previous_alpha = 0.0 if index == 0 else standard.entries[index - 1].alpha
        entries.append(
            DhEntry(
                joint_name=current.joint_name,
                joint_type=current.joint_type,
                theta=current.theta,
                d=current.d,
                a=previous_a,
                alpha=previous_alpha,
                q_offset=current.q_offset,
                dh_sign=current.dh_sign,
                q_min=current.q_min,
                q_max=current.q_max,
            )
        )
    last = standard.entries[-1]
    converted_tool = (
        tx(last.a) @ rx(last.alpha) @ as_np_matrix(standard.model_tool_transform)
    )
    return DhModel(
        convention="modified",
        entries=entries,
        model_base_transform=[row[:] for row in standard.model_base_transform],
        model_tool_transform=as_matrix4(converted_tool),
        source="AUTO_FROM_STANDARD_DH",
        generated_at=datetime.now().astimezone().isoformat(timespec="seconds"),
        note=(
            "采用 Craig MDH: A_i=Tx(a_{i-1})Rx(alpha_{i-1})Rz(theta_i)Tz(d_i)，"
            f"由传统 DH 表等价移项得到，{standard.note}"
        ),
    )


def standard_dh_transform(entry: DhEntry, q_value: float) -> Any:
    if entry.joint_type in {"revolute", "continuous"}:
        theta_value = entry.theta + entry.q_offset + entry.dh_sign * q_value
        d_value = entry.d
    elif entry.joint_type == "prismatic":
        theta_value = entry.theta
        d_value = entry.d + entry.q_offset + entry.dh_sign * q_value
    else:
        raise ToolError(f"DH 表包含不支持的主动关节类型: {entry.joint_type}")
    return rz(theta_value) @ tz(d_value) @ tx(entry.a) @ rx(entry.alpha)


def modified_dh_transform(entry: DhEntry, q_value: float) -> Any:
    if entry.joint_type in {"revolute", "continuous"}:
        theta_value = entry.theta + entry.q_offset + entry.dh_sign * q_value
        d_value = entry.d
    elif entry.joint_type == "prismatic":
        theta_value = entry.theta
        d_value = entry.d + entry.q_offset + entry.dh_sign * q_value
    else:
        raise ToolError(f"MDH 表包含不支持的主动关节类型: {entry.joint_type}")
    return tx(entry.a) @ rx(entry.alpha) @ rz(theta_value) @ tz(d_value)


def dh_fk(model: DhModel, q_values: Sequence[float]) -> Any:
    npl = require_numpy()
    if len(q_values) != len(model.entries):
        raise ToolError(
            f"DH FK 输入维度应为 {len(model.entries)}，实际为 {len(q_values)}"
        )
    t = as_np_matrix(model.model_base_transform)
    for entry, q_value in zip(model.entries, q_values):
        if model.convention == "standard":
            t = t @ standard_dh_transform(entry, float(q_value))
        elif model.convention == "modified":
            t = t @ modified_dh_transform(entry, float(q_value))
        else:
            raise ToolError(f"未知 DH convention: {model.convention}")
    return t @ as_np_matrix(model.model_tool_transform)


# ========================= FK / IK 验证 =========================


def sampling_bounds(
    active_joints: Sequence[UrdfJoint],
) -> Tuple[List[float], List[float]]:
    lower: List[float] = []
    upper: List[float] = []
    for joint in active_joints:
        if joint.joint_type == "continuous":
            low, high = -math.pi, math.pi
        else:
            radius = 0.1 if joint.joint_type == "prismatic" else math.pi
            low, high = joint.limit.lower, joint.limit.upper
            if low is None:
                low = -radius if high is None else min(-radius, high - radius)
            if high is None:
                high = max(radius, low + radius)
        if not math.isfinite(high - low) or high < low:
            raise ToolError(f"关节 {joint.name} 的限位不能用于采样")
        lower.append(float(low))
        upper.append(float(high))
    return lower, upper


def reference_fk(session: Session, q_values: Sequence[float]) -> Any:
    return (
        as_np_matrix(session.external_base_transform)
        @ urdf_fk(session.chain, q_values)
        @ as_np_matrix(session.external_tool_transform)
    )


def model_fk(
    session: Session, model: DhModel | NativeModel, q_values: Sequence[float]
) -> Any:
    fk = native_fk if isinstance(model, NativeModel) else dh_fk
    return (
        as_np_matrix(session.external_base_transform)
        @ fk(model, q_values)
        @ as_np_matrix(session.external_tool_transform)
    )


def generate_joint_samples(
    active_joints: Sequence[UrdfJoint], sample_count: int, seed: int
) -> List[List[float]]:
    lower, upper = sampling_bounds(active_joints)
    rng = random.Random(seed)
    samples: List[List[float]] = []
    zero_or_mid = []
    for low, high in zip(lower, upper):
        zero_or_mid.append(0.0 if low <= 0.0 <= high else low * 0.5 + high * 0.5)
    samples.append(zero_or_mid)
    while len(samples) < sample_count:
        samples.append([rng.uniform(low, high) for low, high in zip(lower, upper)])
    return samples


def validation_samples(
    active_joints: Sequence[UrdfJoint], sample_count: int, seed: int
) -> List[List[float]]:
    """原始随机序列不变，另覆盖逐轴两端、全轴极限与交错极限"""
    if type(sample_count) is not int or sample_count < 1:
        raise ToolError("FK 样本数必须为正整数")
    samples = generate_joint_samples(active_joints, sample_count, seed)
    lower, upper = sampling_bounds(active_joints)
    boundary = [lower, upper]
    for bounds in (lower, upper):
        for index, value in enumerate(bounds):
            q = samples[0].copy()
            q[index] = value
            boundary.append(q)
    for parity in (0, 1):
        boundary.append([lo if i % 2 == parity else hi
                         for i, (lo, hi) in enumerate(zip(lower, upper))])
    seen = {tuple(samples[0])}
    for q in boundary:
        if tuple(q) not in seen:
            samples.append(q)
            seen.add(tuple(q))
    return samples


def check_model_geometry(session: Session, model: DhModel | NativeModel) -> None:
    active = session.active_joints
    if not active or [(j.name, j.joint_type) for j in active] != [
        (e.joint_name, e.joint_type) for e in model.entries
    ]:
        raise ToolError("模型轴序或类型与当前主动关节链不一致")
    as_rigid_transform(model.model_base_transform)
    as_rigid_transform(model.model_tool_transform)
    if isinstance(model, NativeModel):
        if model.convention != "native":
            raise ToolError(f"未知原生约定 {model.convention}")
        for native in model.entries:
            as_rigid_transform(native.origin)
            if len(native.axis) != 3 or not math.isclose(math.hypot(*native.axis), 1.0):
                raise ToolError(f"关节 {native.joint_name} 的原生轴必须是单位向量")
        return
    if model.convention not in {"standard", "modified"}:
        raise ToolError(f"未知 DH 约定 {model.convention}")
    for entry in model.entries:
        numeric = [entry.theta, entry.d, entry.a, entry.alpha, entry.q_offset, entry.dh_sign]
        if not all(isinstance(value, (int, float)) and math.isfinite(value) for value in numeric):
            raise ToolError(f"关节 {entry.joint_name} 的 DH 参数应为有限数")
        if entry.dh_sign not in {-1.0, 1.0}:
            raise ToolError(f"关节 {entry.joint_name} 的 dh_sign 应为 ±1")


def validate_fk_model(
    session: Session,
    model: DhModel | NativeModel,
    sample_count: int = 1000,
    seed: int = 20260726,
    position_tolerance_m: float = 1e-7,
    rotation_tolerance_rad: float = 1e-7,
    cancelled: Optional[Callable[[], bool]] = None,
) -> FkValidationResult:
    ensure_chain(session)
    revision = session.revision
    session.fk_results.pop(model.convention, None)
    if not all(math.isfinite(x) and x >= 0 for x in (position_tolerance_m, rotation_tolerance_rad)):
        raise ToolError("FK 误差阈值须为非负有限数")
    if cancelled and cancelled():
        raise ToolError("验证已取消")
    as_rigid_transform(session.external_base_transform)
    as_rigid_transform(session.external_tool_transform)
    check_model_geometry(session, model)
    samples = validation_samples(session.active_joints, sample_count, seed)
    position_errors: List[float] = []
    rotation_errors: List[float] = []
    for q_values in samples:
        if session.revision != revision or (cancelled and cancelled()):
            raise ToolError("验证已取消")
        reference = reference_fk(session, q_values)
        candidate = model_fk(session, model, q_values)
        distance = math.dist(reference[:3, 3], candidate[:3, 3])
        angle = rotation_error_rad(reference, candidate)
        if not math.isfinite(distance) or not math.isfinite(angle):
            raise ToolError(f"{model.convention} 正运动学计算出现非有限数")
        position_errors.append(distance)
        rotation_errors.append(angle)

    max_position = max(position_errors)
    max_rotation = max(rotation_errors)
    total = len(samples)
    result = FkValidationResult(
        convention=model.convention,
        sample_count=total,
        seed=seed,
        max_position_error_m=max_position,
        mean_position_error_m=sum(position_errors) / total,
        rms_position_error_m=math.hypot(*position_errors) / math.sqrt(total),
        max_rotation_error_rad=max_rotation,
        mean_rotation_error_rad=sum(rotation_errors) / total,
        rms_rotation_error_rad=math.hypot(*rotation_errors) / math.sqrt(total),
        position_tolerance_m=position_tolerance_m,
        rotation_tolerance_rad=rotation_tolerance_rad,
        passed=max_position <= position_tolerance_m and max_rotation <= rotation_tolerance_rad,
        validated_at=datetime.now().astimezone().isoformat(timespec="seconds"),
        max_position_q=samples[position_errors.index(max_position)],
        max_rotation_q=samples[rotation_errors.index(max_rotation)],
        boundary_count=total - sample_count,
        revision=revision,
        source_sha256=ensure_model(session).source_sha256,
    )
    if session.revision != revision or (cancelled and cancelled()):
        raise ToolError("验证已取消")
    session.fk_results[model.convention] = result
    return result


def pose_residual(current: Any, target: Any) -> Any:
    require_scipy()
    position = current[:3, 3] - target[:3, 3]
    rotation_relative = target[:3, :3] @ current[:3, :3].T
    rotation_vector = Rotation.from_matrix(rotation_relative).as_rotvec()
    return np.concatenate([position, rotation_vector])  # type: ignore[union-attr]


def solve_numeric_ik(
    fk_function: Any,
    target: Any,
    seed_values: Sequence[float],
    lower: Sequence[float],
    upper: Sequence[float],
    max_evaluations: int = 300,
) -> Tuple[Any, float, float]:
    require_scipy()
    npl = require_numpy()
    lower_array = npl.asarray(lower, dtype=float)
    upper_array = npl.asarray(upper, dtype=float)
    seed_array = npl.clip(
        npl.asarray(seed_values, dtype=float), lower_array, upper_array
    )

    # 固定在同一上下限的轴保持原值，避免人为放宽限位
    free = upper_array > lower_array

    def residual(values: Any) -> Any:
        q_values = seed_array.copy()
        q_values[free] = values
        return pose_residual(fk_function(q_values), target)

    solved = seed_array.copy()
    if free.any():
        solution = least_squares(
            residual,
            seed_array[free],
            bounds=(lower_array[free], upper_array[free]),
            method="trf",
            max_nfev=max_evaluations,
            xtol=1e-11,
            ftol=1e-11,
            gtol=1e-11,
        )
        solved[free] = solution.x
    solved_transform = fk_function(solved)
    position_error = float(npl.linalg.norm(solved_transform[:3, 3] - target[:3, 3]))
    rotation_error = rotation_error_rad(target, solved_transform)
    return solved, position_error, rotation_error


def validate_ik_backends(
    session: Session,
    selected_conventions: Sequence[str],
    sample_count: int = 10,
    seed: int = 20260726,
    position_tolerance_m: float = 1e-5,
    rotation_tolerance_rad: float = 1e-4,
) -> IkValidationResult:
    ensure_chain(session)
    require_scipy()
    session.ik_result = None
    as_rigid_transform(session.external_base_transform)
    as_rigid_transform(session.external_tool_transform)
    if not all(math.isfinite(x) and x >= 0 for x in (position_tolerance_m, rotation_tolerance_rad)):
        raise ToolError("IK 误差阈值须为非负有限数")
    if sample_count < 1:
        raise ToolError("IK 样本数必须大于 0")
    lower, upper = sampling_bounds(session.active_joints)
    rng = random.Random(seed)
    targets = generate_joint_samples(session.active_joints, sample_count, seed + 1)

    backend_functions: Dict[str, Any] = {
        "URDF": lambda q: reference_fk(session, q),
    }
    for convention in selected_conventions:
        model = (generate_native_model(session) if convention == "native"
                 else session.dh_models.get(convention))
        if model is None:
            raise ToolError(f"未找到 {convention} DH 模型")
        check_model_geometry(session, model)
        backend_functions[convention] = lambda q, current=model: model_fk(
            session, current, q
        )

    accumulators: Dict[str, Dict[str, Any]] = {
        name: {"success": 0, "position": [], "rotation": []}
        for name in backend_functions
    }
    for target_q in targets:
        target = reference_fk(session, target_q)
        seed_values = []
        for value, low, high in zip(target_q, lower, upper):
            span = high - low
            seed_values.append(
                min(high, max(low, value + rng.uniform(-0.2, 0.2) * span))
            )
        for name, fk_function in backend_functions.items():
            solved, position_error, rotation_error = solve_numeric_ik(
                fk_function, target, seed_values, lower, upper
            )
            replay = reference_fk(session, solved)
            position_error = max(position_error, math.dist(replay[:3, 3], target[:3, 3]))
            rotation_error = max(rotation_error, rotation_error_rad(target, replay))
            accumulators[name]["position"].append(position_error)
            accumulators[name]["rotation"].append(rotation_error)
            if (
                position_error <= position_tolerance_m
                and rotation_error <= rotation_tolerance_rad
            ):
                accumulators[name]["success"] += 1

    results: List[IkBackendResult] = []
    for name, values in accumulators.items():
        positions = values["position"]
        rotations = values["rotation"]
        success = int(values["success"])
        results.append(
            IkBackendResult(
                backend=name,
                sample_count=sample_count,
                success_count=success,
                success_rate=success / sample_count,
                max_position_residual_m=max(positions),
                mean_position_residual_m=sum(positions) / len(positions),
                max_rotation_residual_rad=max(rotations),
                mean_rotation_residual_rad=sum(rotations) / len(rotations),
            )
        )
    result = IkValidationResult(
        sample_count=sample_count,
        seed=seed,
        position_tolerance_m=position_tolerance_m,
        rotation_tolerance_rad=rotation_tolerance_rad,
        backend_results=results,
        note=(
            "IK 使用相同的有界最小二乘求解器和初值，"
            "各解须在求解模型和原始 URDF 上同时满足目标位姿误差要求"
        ),
        validated_at=datetime.now().astimezone().isoformat(timespec="seconds"),
    )
    session.ik_result = result
    return result


# ========================= 交互输入 =========================


def print_header(title: str) -> None:
    print("\n" + "=" * 72)
    print(title)
    print("=" * 72)


def prompt_text(
    prompt: str, default: Optional[str] = None, allow_empty: bool = False
) -> str:
    suffix = f" [{default}]" if default is not None else ""
    while True:
        try:
            value = input(f"{prompt}{suffix}: ").strip()
        except EOFError as exc:
            raise KeyboardInterrupt from exc
        if value:
            return value
        if default is not None:
            return default
        if allow_empty:
            return ""
        print("输入不能为空")


def prompt_int(
    prompt: str,
    default: Optional[int] = None,
    minimum: Optional[int] = None,
    maximum: Optional[int] = None,
) -> int:
    while True:
        raw = prompt_text(prompt, str(default) if default is not None else None)
        try:
            value = int(raw)
        except ValueError:
            print("请输入整数")
            continue
        if minimum is not None and value < minimum:
            print(f"输入不能小于 {minimum}")
            continue
        if maximum is not None and value > maximum:
            print(f"输入不能大于 {maximum}")
            continue
        return value


def prompt_float(
    prompt: str, default: Optional[float] = None, allow_none: bool = False
) -> Optional[float]:
    default_text = format_float(default) if default is not None else None
    while True:
        raw = prompt_text(prompt, default_text, allow_empty=allow_none)
        if allow_none and raw == "":
            return None
        try:
            value = float(raw)
        except ValueError:
            print("请输入浮点数")
            continue
        if not math.isfinite(value):
            print("请输入有限数")
            continue
        return value


def prompt_choice(
    title: str, options: Sequence[str], default_index: Optional[int] = None
) -> int:
    print(title)
    for index, option in enumerate(options, start=1):
        marker = " · 默认" if default_index == index - 1 else ""
        print(f"  {index}. {option}{marker}")
    default = default_index + 1 if default_index is not None else None
    return prompt_int("请选择", default, 1, len(options)) - 1


def prompt_yes_no(prompt: str, default: bool = True) -> bool:
    suffix = "[Y/n]" if default else "[y/N]"
    while True:
        raw = input(f"{prompt} {suffix}: ").strip().lower()
        if not raw:
            return default
        if raw in {"y", "yes", "1", "是"}:
            return True
        if raw in {"n", "no", "0", "否"}:
            return False
        print("请输入 y 或 n")


def choose_name(title: str, names: Sequence[str], default: Optional[str] = None) -> str:
    if not names:
        raise ToolError(f"{title} 没有可选项")
    default_index = names.index(default) if default in names else None
    return names[prompt_choice(title, names, default_index)]


def discover_files(directory: Path, pattern: str, limit: int = 200) -> List[Path]:
    result: List[Path] = []
    try:
        for path in directory.rglob(pattern):
            if path.is_file():
                result.append(path.resolve())
                if len(result) >= limit:
                    break
    except OSError:
        pass
    return sorted(result, key=lambda item: str(item))


def ensure_model(session: Session) -> UrdfModel:
    if session.model is None:
        raise ToolError("请先加载 URDF")
    return session.model


def ensure_chain(session: Session) -> List[UrdfJoint]:
    ensure_model(session)
    if not session.chain or session.base_link is None or session.tcp_link is None:
        raise ToolError("请先配置 base_link 与 tcp_link")
    return session.chain


def menu_select_urdf(session: Session) -> None:
    print_header("选择 URDF 文件")
    found = discover_files(Path.cwd(), "*.urdf")
    mode = prompt_choice(
        "文件选择方式",
        [f"从当前目录发现的 {len(found)} 个文件中选择", "手动输入 URDF 路径"],
        0 if found else 1,
    )
    if mode == 0 and found:
        display = [os.path.relpath(path, Path.cwd()) for path in found]
        path = found[prompt_choice("选择 URDF", display)]
    else:
        path = Path(os.path.expanduser(prompt_text("URDF 路径")))
    model = parse_urdf(path)
    session.model = model
    session.clear_chain_dependent_config()
    print(f"已加载: {model.path}")
    print(f"机器人名称: {model.robot_name}")
    print(f"link 数量: {len(model.links)}，joint 数量: {len(model.joints)}")
    if prompt_yes_no("现在选择机械臂 base_link 与 tcp_link", True):
        menu_configure_chain(session)


def menu_configure_chain(session: Session) -> None:
    model = ensure_model(session)
    print_header("配置机械臂串联链")
    roots = root_links(model)
    leaves = leaf_links(model)
    print("URDF 根 link:", ", ".join(roots) if roots else "未识别")
    print("URDF 叶 link:", ", ".join(leaves) if leaves else "未识别")
    default_base = session.base_link or (roots[0] if len(roots) == 1 else None)
    base_link = choose_name("选择 base_link", model.links, default_base)
    reachable: List[str] = []
    for link in model.links:
        try:
            find_joint_chain(model, base_link, link)
            reachable.append(link)
        except ToolError as exc:
            if link in leaves:
                print(f"{link} 不可用: {exc}")
    default_tip = session.tcp_link if session.tcp_link in reachable else None
    reachable_leaves = [link for link in leaves if link in reachable]
    if default_tip is None and len(reachable_leaves) == 1:
        default_tip = reachable_leaves[0]
    tcp_link = choose_name("选择 tcp_link", reachable, default_tip)
    select_chain(session, base_link, tcp_link)
    chain = session.chain
    print(f"已选择链: {base_link} -> {tcp_link}")
    print(f"链中 joint 总数: {len(chain)}，主动自由度: {len(session.active_joints)}")
    for index, joint in enumerate(chain):
        print(
            f"  {index}: {joint.name} [{joint_type_display(joint.joint_type)}] {joint.parent} -> {joint.child}"
        )
    if prompt_yes_no("立即自动生成 DH/MDH", True):
        menu_auto_generate_dh(session)


def show_chain(session: Session) -> None:
    ensure_chain(session)
    print_header("URDF 串联关节链与零位轴线")
    records = compute_zero_records(session.chain)
    for index, (joint, transform, point, axis) in enumerate(records):
        print(f"\n[{index}] {joint.name} [{joint_type_display(joint.joint_type)}]")
        print(f"  {joint.parent} -> {joint.child}")
        print(f"  origin xyz（m）: {format_vec(joint.origin_xyz)}")
        print(f"  origin rpy（rad）: {format_vec(joint.origin_rpy)}")
        print(f"  零位原点在 base 中的位置（m）: {format_vec(point)}")
        if axis is None:
            print("  运动轴: 不适用")
        else:
            print(f"  axis local: {format_vec(joint.axis)}")
            print(f"  axis in base at q=0: {format_vec(axis)}")
        print("  T_base_to_child_zero")
        print(format_matrix(as_matrix4(transform)))


def print_dh_model(model: DhModel) -> None:
    title = "传统 DH" if model.convention == "standard" else "Craig 改进 DH"
    print_header(title)
    print(f"来源: {model.source}")
    print(f"说明: {model.note}")
    print("模型 base transform")
    print(format_matrix(model.model_base_transform))
    print("模型 tool transform")
    print(format_matrix(model.model_tool_transform))
    print(
        "\n序号  joint        theta          d              a              alpha          q_offset       sign"
    )
    for index, entry in enumerate(model.entries):
        print(
            f"{index:<5} {entry.joint_name:<12} "
            f"{entry.theta:<14.8g} {entry.d:<14.8g} {entry.a:<14.8g} "
            f"{entry.alpha:<14.8g} {entry.q_offset:<14.8g} {entry.dh_sign:<4.0f}"
        )


def print_fk_result(result: FkValidationResult) -> None:
    name = {"standard": "传统 DH", "modified": "Craig MDH", "native": "原生链"}[result.convention]
    print(f"\n{name} FK 验证: {'通过' if result.passed else '未通过'}")
    print(f"  样本数: {result.sample_count}，含 {result.boundary_count} 组边界样本，随机种子: {result.seed}")
    print(f"  最大位置误差: {result.max_position_error_m:.6e} m")
    print(f"  最差位置对应 q = {format_vec(result.max_position_q)}")
    print(f"  平均位置误差: {result.mean_position_error_m:.6e} m")
    print(f"  最大姿态误差: {result.max_rotation_error_rad:.6e} rad")
    print(f"  最差姿态对应 q = {format_vec(result.max_rotation_q)}")
    print(f"  平均姿态误差: {result.mean_rotation_error_rad:.6e} rad")
    print(
        f"  判定阈值: position <= {result.position_tolerance_m:.3e} m，"
        f"rotation <= {result.rotation_tolerance_rad:.3e} rad"
    )


def menu_auto_generate_dh(session: Session) -> None:
    ensure_chain(session)
    print_header("从 URDF 自动生成 DH/MDH")
    choice = prompt_choice(
        "生成类型",
        ["同时生成传统 DH 与改进 DH", "只生成传统 DH", "只生成改进 DH"],
        0,
    )
    standard = generate_standard_dh(session)
    if choice in {0, 1}:
        session.dh_models["standard"] = standard
    else:
        session.dh_models.pop("standard", None)
    if choice in {0, 2}:
        session.dh_models["modified"] = convert_standard_to_modified(standard)
    else:
        session.dh_models.pop("modified", None)
    session.revision += 1
    session.fk_results.clear()
    session.ik_result = None
    print("自动生成完成")
    for convention in ("standard", "modified"):
        model = session.dh_models.get(convention)
        if model is not None:
            print_dh_model(model)
    if prompt_yes_no("立即执行随机 FK 精度验证", True):
        sample_count = prompt_int("FK 随机样本数", 1000, 1, 100000)
        run_fk_validation(session, list(session.dh_models), sample_count)


def edit_dh_entry(entry: DhEntry) -> None:
    entry.theta = float(prompt_float("theta（rad）", entry.theta))
    entry.d = float(prompt_float("d（m）", entry.d))
    entry.a = float(prompt_float("a（m）", entry.a))
    entry.alpha = float(prompt_float("alpha（rad）", entry.alpha))
    entry.q_offset = float(prompt_float("q_offset（rad 或 m）", entry.q_offset))
    while True:
        sign = float(prompt_float("dh_sign（+1/-1）", entry.dh_sign))
        if sign in {-1.0, 1.0}:
            entry.dh_sign = sign
            break
        print("dh_sign 只能为 +1 或 -1")


def menu_view_or_edit_dh(session: Session) -> None:
    ensure_chain(session)
    if not session.dh_models:
        if prompt_yes_no("尚未生成 DH，是否立即自动生成", True):
            menu_auto_generate_dh(session)
            return
        raise ToolError("当前没有 DH/MDH 模型")
    conventions = list(session.dh_models)
    convention = conventions[
        prompt_choice(
            "选择模型",
            ["传统 DH" if c == "standard" else "Craig 改进 DH" for c in conventions],
        )
    ]
    model = session.dh_models[convention]
    print_dh_model(model)
    if not prompt_yes_no("是否手工修正参数", False):
        return
    while True:
        options = [
            f"{index}: {entry.joint_name}" for index, entry in enumerate(model.entries)
        ] + ["返回"]
        choice = prompt_choice("选择关节", options)
        if choice == len(model.entries):
            break
        edited = DhEntry(**asdict(model.entries[choice]))
        edit_dh_entry(edited)
        model.entries[choice] = edited
        session.revision += 1
        model.source = "AUTO_THEN_MANUAL_EDIT"
        model.note += "，参数已被人工修改"
        session.fk_results.clear()
        session.ik_result = None
        print_dh_model(model)


def run_fk_validation(
    session: Session, conventions: Sequence[str], sample_count: int
) -> None:
    print_header("各模型与 URDF 的正运动学精度比较")
    seed = prompt_int("随机种子", 20260726, 0)
    position_tolerance = float(prompt_float("最大允许位置误差（m）", 1e-7))
    rotation_tolerance = float(prompt_float("最大允许姿态误差（rad）", 1e-7))
    for convention in conventions:
        model = (generate_native_model(session) if convention == "native"
                 else session.dh_models.get(convention))
        if model is None:
            raise ToolError(f"未找到 {convention} 模型")
        result = validate_fk_model(
            session,
            model,
            sample_count=sample_count,
            seed=seed,
            position_tolerance_m=position_tolerance,
            rotation_tolerance_rad=rotation_tolerance,
        )
        print_fk_result(result)


def print_ik_result(result: IkValidationResult) -> None:
    print_header("URDF / DH / MDH 数值 IK 交叉验证")
    print(result.note)
    print(
        f"样本数: {result.sample_count}，位置阈值: {result.position_tolerance_m:.3e} m，"
        f"姿态阈值: {result.rotation_tolerance_rad:.3e} rad"
    )
    for backend in result.backend_results:
        print(f"\n后端: {backend.backend}")
        print(
            f"  成功: {backend.success_count}/{backend.sample_count} ({backend.success_rate:.1%})"
        )
        print(f"  最大位置残差: {backend.max_position_residual_m:.6e} m")
        print(f"  平均位置残差: {backend.mean_position_residual_m:.6e} m")
        print(f"  最大姿态残差: {backend.max_rotation_residual_rad:.6e} rad")
        print(f"  平均姿态残差: {backend.mean_rotation_residual_rad:.6e} rad")


def menu_validate_current(session: Session) -> None:
    ensure_chain(session)
    if not session.dh_models and prompt_yes_no("是否先自动生成 DH/MDH，选择否可单独验证原生链", True):
        menu_auto_generate_dh(session)
        return
    mode = prompt_choice("验证内容", ["只验证 FK", "验证 FK + 数值 IK"], 0)
    selected = [*session.dh_models, "native"]
    if len(selected) > 1:
        names = {"standard": "传统 DH", "modified": "Craig MDH", "native": "原生链"}
        choice = prompt_choice(
            "选择模型", ["验证当前全部模型"] + [names[c] for c in selected], 0
        )
        if choice > 0:
            selected = [selected[choice - 1]]
    sample_count = prompt_int("FK 随机样本数", 1000, 1, 100000)
    run_fk_validation(session, selected, sample_count)
    if mode == 1:
        ik_samples = prompt_int("IK 随机目标数量", 10, 1, 200)
        seed = prompt_int("IK 随机种子", 20260726, 0)
        position_tolerance = float(prompt_float("IK 位置残差阈值（m）", 1e-5))
        rotation_tolerance = float(prompt_float("IK 姿态残差阈值（rad）", 1e-4))
        result = validate_ik_backends(
            session,
            selected,
            sample_count=ik_samples,
            seed=seed,
            position_tolerance_m=position_tolerance,
            rotation_tolerance_rad=rotation_tolerance,
        )
        print_ik_result(result)


# ========================= Transmission 与附加变换 =========================


def mcu_module() -> Any:
    # 延迟导入，让终端、包入口和本地服务使用同一套模型类型与异常
    if __package__:
        from . import mcu_export
    else:
        import mcu_export
    return mcu_export


def default_transmission(active_joints: Sequence[UrdfJoint]) -> List[TransmissionEntry]:
    return [
        TransmissionEntry(
            joint_name=joint.name,
            joint_index=index,
            actuator_slot=index,
            actuator_id=index + 1,
            joint_min=joint.limit.lower,
            joint_max=joint.limit.upper,
        )
        for index, joint in enumerate(active_joints)
    ]


def prompt_transmission_direction(entry: TransmissionEntry) -> None:
    """仅修改单个关节的执行器映射方向，不改变其他 Transmission 参数"""
    while True:
        direction = float(
            prompt_float(
                f"{entry.joint_name} 的 direction（+1/-1）",
                entry.direction,
            )
        )
        if direction in {-1.0, 1.0}:
            entry.direction = direction
            return
        print("direction 只能为 +1 或 -1")


def edit_transmission(
    entry: TransmissionEntry, max_slot: int, joint_type: str = "revolute"
) -> None:
    entry.actuator_slot = prompt_int(
        "执行器槽位 actuator_slot", entry.actuator_slot, 0, max_slot
    )
    entry.actuator_id = prompt_int(
        "执行器通信 ID actuator_id", entry.actuator_id, 0, 0xffffffff
    )
    if joint_type == "prismatic":
        choice = prompt_choice("执行器位置单位", ["rad", "m"], int(entry.actuator_unit == "m"))
        entry.actuator_unit = ("rad", "m")[choice]
    else:
        entry.actuator_unit = "rad"
    entry.wrap = ""
    if joint_type == "continuous" and prompt_yes_no("确认执行器使用累计多圈位置", False):
        entry.wrap = "unwrapped"
    print(f"关节单位 {'m' if joint_type == 'prismatic' else 'rad'}，执行器单位 {entry.actuator_unit}")
    prompt_transmission_direction(entry)
    while True:
        reduction = float(prompt_float("执行器每单位关节量的正比例 reduction", entry.reduction))
        if reduction > 0.0:
            entry.reduction = reduction
            break
        print("reduction 必须大于 0")
    entry.joint_zero = float(
        prompt_float("同一标定姿态的 URDF joint_zero", entry.joint_zero)
    )
    entry.actuator_zero = float(
        prompt_float("同一标定姿态的 actuator_zero", entry.actuator_zero)
    )
    entry.joint_min = prompt_float(
        "URDF 关节下限，留空表示不适用", entry.joint_min, True
    )
    entry.joint_max = prompt_float(
        "URDF 关节上限，留空表示不适用", entry.joint_max, True
    )
    entry.actuator_min = float(prompt_float("执行器安全下限", entry.actuator_min))
    entry.actuator_max = float(prompt_float("执行器安全上限", entry.actuator_max))


def show_transmission(session: Session) -> None:
    """以紧凑表格显示当前关节—执行器映射"""
    print_header("当前关节—执行器映射 Transmission")
    print(
        "序号  joint       slot  actuator_id  direction  reduction  "
        "joint_zero  actuator_zero  unit  wrap"
    )
    print("-" * 88)
    for entry in session.transmission:
        print(
            f"{entry.joint_index:>4}  "
            f"{entry.joint_name:<10}  "
            f"{entry.actuator_slot:>4}  "
            f"{entry.actuator_id:>11}  "
            f"{entry.direction:>9.0f}  "
            f"{entry.reduction:>9.6g}  "
            f"{entry.joint_zero:>10.6g}  "
            f"{entry.actuator_zero:>13.6g}  {entry.actuator_unit}  {entry.wrap}"
        )
        print(
            f"      关节工作区间 {entry.joint_min} 至 {entry.joint_max}，"
            f"执行器范围 {entry.actuator_min} 至 {entry.actuator_max}"
        )
    print("\ndirection = +1：执行器读数增大时，URDF q_joint 增大")
    print("direction = -1：执行器读数增大时，URDF q_joint 减小")


def menu_transmission_direction_only(session: Session) -> None:
    """只配置每个关节的 direction，其余映射参数保持不变"""
    print_header("仅配置各关节执行器方向 direction")
    print("该模式只修改 direction，不会改变 actuator_id、slot、reduction、零位或限位")
    print("方向必须结合真机低速单关节点动、编码器反馈或外部测量确认")

    while True:
        options = [
            f"{entry.joint_index}: {entry.joint_name}，当前 direction={entry.direction:+.0f}"
            for entry in session.transmission
        ] + ["按关节顺序批量配置全部方向", "查看当前映射", "返回"]
        choice = prompt_choice("选择需要配置的关节", options)
        count = len(session.transmission)
        if choice < count:
            prompt_transmission_direction(session.transmission[choice])
        elif choice == count:
            for entry in session.transmission:
                print(f"\n关节 {entry.joint_name}")
                prompt_transmission_direction(entry)
        elif choice == count + 1:
            show_transmission(session)
        else:
            break


def menu_transmission_full(session: Session) -> None:
    """完整配置 Transmission 的全部字段"""
    while True:
        options = [
            f"{entry.joint_index}: {entry.joint_name} -> actuator_id={entry.actuator_id}"
            for entry in session.transmission
        ] + ["逐关节批量完整配置", "查看当前映射", "返回"]
        choice = prompt_choice("选择完整配置项目", options)
        count = len(session.transmission)
        if choice <= count:
            for index in (range(count) if choice == count else [choice]):
                entry = session.transmission[index]
                print(f"\n关节 {entry.joint_name}")
                edit_transmission(entry, count - 1, session.active_joints[index].joint_type)
        elif choice == count + 1:
            show_transmission(session)
        else:
            break


def menu_transmission(session: Session) -> None:
    ensure_chain(session)
    active = session.active_joints
    if not session.transmission or [e.joint_name for e in session.transmission] != [
        j.name for j in active
    ]:
        session.transmission = default_transmission(active)

    print_header("配置关节—执行器映射 Transmission")
    print("direction 无法仅凭 URDF 确认，必须结合真机低速点动或外部测量")
    print("只需要修正电机安装正反方向时，可直接进入方向配置")

    while True:
        choice = prompt_choice(
            "Transmission 配置模式",
            [
                "仅配置每个关节的方向 direction",
                "完整配置 Transmission 全部参数",
                "查看当前映射",
                "恢复默认映射",
                "返回主菜单",
            ],
            0,
        )
        if choice == 0:
            menu_transmission_direction_only(session)
        elif choice == 1:
            menu_transmission_full(session)
        elif choice == 2:
            show_transmission(session)
        elif choice == 3:
            if prompt_yes_no("确认恢复默认映射", False):
                session.transmission = default_transmission(active)
                print("已恢复默认映射，direction 全部为 +1")
        else:
            break


def prompt_transform(name: str, current: Matrix4) -> Matrix4:
    mode = prompt_choice(
        f"配置 {name}",
        ["通过 xyz/rpy 设置", "直接输入 4x4 矩阵", "恢复单位矩阵", "保持不变"],
        3,
    )
    if mode == 0:
        xyz = (
            float(prompt_float("x（m）", current[0][3])),
            float(prompt_float("y（m）", current[1][3])),
            float(prompt_float("z（m）", current[2][3])),
        )
        rpy = (
            float(prompt_float("roll（rad）", 0.0)),
            float(prompt_float("pitch（rad）", 0.0)),
            float(prompt_float("yaw（rad）", 0.0)),
        )
        return as_matrix4(rpy_xyz_transform(xyz, rpy))
    if mode == 1:
        matrix: Matrix4 = []
        print("按行输入，每行 4 个数")
        for row_index in range(4):
            while True:
                parts = prompt_text(f"第 {row_index + 1} 行").replace(",", " ").split()
                if len(parts) != 4:
                    print("每行必须有 4 个数")
                    continue
                try:
                    row = [float(value) for value in parts]
                except ValueError:
                    print("存在无效数字")
                    continue
                matrix.append(row)
                break
        as_rigid_transform(matrix)
        return matrix
    if mode == 2:
        return identity4()
    return current


def menu_external_transforms(session: Session) -> None:
    ensure_chain(session)
    print_header("配置链外附加 base/tool transform")
    print("这些矩阵位于 URDF 选链之外，自动 DH 自己还会生成 model_base/model_tool")
    base = prompt_transform("外部 base transform", session.external_base_transform)
    tool = prompt_transform("外部 tool transform", session.external_tool_transform)
    session.external_base_transform = base
    session.external_tool_transform = tool
    session.revision += 1
    session.fk_results.clear()
    session.ik_result = None


# ========================= 配置校验 =========================


def validate_session(session: Session) -> List[str]:
    errors: List[str] = []
    warnings: List[str] = []
    if session.model is None:
        errors.append("未加载 URDF")
    if not session.chain:
        errors.append("未配置有效串联链")
    active_names = [joint.name for joint in session.active_joints]
    for joint in session.chain:
        if joint.joint_type in SUPPORTED_ACTIVE_JOINT_TYPES:
            norm = math.sqrt(sum(value * value for value in joint.axis))
            if norm <= EPS:
                errors.append(f"关节 {joint.name} 的 axis 为零向量")
            elif abs(norm - 1.0) > 1e-5:
                warnings.append(f"关节 {joint.name} 的 axis 未归一化，norm={norm:.8g}")
        if joint.joint_type == "revolute":
            if joint.limit.lower is None or joint.limit.upper is None:
                warnings.append(f"旋转关节 {joint.name} 缺少 lower/upper")
            elif joint.limit.lower > joint.limit.upper:
                errors.append(f"关节 {joint.name} lower > upper")
        if joint.joint_type in {"revolute", "continuous"}:
            for field_name, value in (
                ("lower", joint.limit.lower),
                ("upper", joint.limit.upper),
            ):
                if value is not None and abs(value) > TWO_PI + 0.25:
                    warnings.append(
                        f"关节 {joint.name} 的 {field_name}={value:.8g} rad 异常，可能误填 degree"
                    )

    for label, transform in (("基座", session.external_base_transform),
                             ("工具", session.external_tool_transform)):
        try:
            as_rigid_transform(transform)
        except ToolError as exc:
            errors.append(f"外部{label}变换无效: {exc}")
    if not session.dh_models and active_names:
        warnings.append("尚未自动生成 DH/MDH")
    for convention, model in session.dh_models.items():
        try:
            if model.convention != convention:
                raise ToolError("约定与模型标识不一致")
            check_model_geometry(session, model)
        except ToolError as exc:
            errors.append(f"{convention} 模型无效: {exc}")
        result = session.fk_results.get(convention)
        if result is None or result.revision != session.revision:
            warnings.append(f"{convention} DH 尚未执行当前版本的 FK 精度验证")
        elif not result.passed:
            errors.append(
                f"{convention} DH FK 验证未通过：最大位置误差={result.max_position_error_m:.3e} m，"
                f"最大姿态误差={result.max_rotation_error_rad:.3e} rad"
            )

    if not session.transmission and active_names:
        warnings.append(
            "尚未配置关节—执行器映射，该项不影响 DH 精度验证，但不能直接控制真机"
        )
    if session.transmission:
        errors.extend(mcu_module().transmission_errors(session))

    return [f"{ERROR_PREFIX} {value}" for value in errors] + [
        f"{WARNING_PREFIX} {value}" for value in warnings
    ]


def show_validation(session: Session) -> None:
    print_header("当前配置完整性校验")
    messages = validate_session(session)
    if not messages:
        print("通过：未发现错误或警告")
        return
    for message in messages:
        print(message)
    print(
        f"\n错误数: {sum(message.startswith(ERROR_PREFIX) for message in messages)}，"
        f"警告数: {sum(message.startswith(WARNING_PREFIX) for message in messages)}"
    )


# ========================= TXT 报告与重新加载 =========================


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(65536), b""):
            digest.update(chunk)
    return digest.hexdigest()


def session_to_payload(session: Session) -> Dict[str, Any]:
    model = ensure_model(session)
    ensure_chain(session)
    ensure_source_unchanged(model)
    # 保留 v3 旧版映射字段，特殊单位和累计多圈模式仅供能识别扩展的读者使用
    mapping = [asdict(entry) for entry in session.transmission]
    extended = any(entry.actuator_unit != "rad" or entry.wrap for entry in session.transmission)
    if not extended:
        for row in mapping:
            row.pop("actuator_unit")
            row.pop("wrap")
    return {
        "report_version": 3,
        "source_urdf": str(model.path),
        "source_sha256": model.source_sha256,
        "robot_name": model.robot_name,
        "base_link": session.base_link,
        "tcp_link": session.tcp_link,
        "external_base_transform": session.external_base_transform,
        "external_tool_transform": session.external_tool_transform,
        "dh_models": {
            convention: {
                "convention": dh_model.convention,
                "entries": [asdict(entry) for entry in dh_model.entries],
                "model_base_transform": dh_model.model_base_transform,
                "model_tool_transform": dh_model.model_tool_transform,
                "source": dh_model.source,
                "generated_at": dh_model.generated_at,
                "note": dh_model.note,
            }
            for convention, dh_model in session.dh_models.items()
        },
        "joint_limits": {joint.name: asdict(joint.limit) for joint in session.active_joints},
        "transmission": [] if extended else mapping,
        **({"transmission_extended": mapping} if extended else {}),
        "fk_results": {key: asdict(value) for key, value in session.fk_results.items()},
        "ik_result": (
            asdict(session.ik_result) if session.ik_result is not None else None
        ),
    }


def build_report(session: Session) -> str:
    model = ensure_model(session)
    ensure_chain(session)
    lines: List[str] = []
    add = lines.append
    add("URDF 机械臂 DH/MDH 自动生成与验证报告")
    add("=" * 72)
    add("报告格式版本(report_version) = 3")
    add(
        f"生成时间(generated_at) = {datetime.now().astimezone().isoformat(timespec='seconds')}"
    )
    add(f"源 URDF 路径(source_urdf) = {model.path}")
    add(f"源文件 SHA-256(source_sha256) = {model.source_sha256}")
    add(f"机器人名称(robot_name) = {model.robot_name}")
    add(f"基座 link(base_link) = {session.base_link}")
    add(f"末端 link(tcp_link) = {session.tcp_link}")
    add(f"串联链 joint 总数（包含 fixed joint） = {len(session.chain)}")
    add(f"主动自由度 DOF = {len(session.active_joints)}")
    add("")
    add("[坐标语义]")
    add("q_joint = URDF 数学关节坐标")
    add("q_dh = dh_sign * q_joint + q_offset")
    add("传统 DH: A_i = Rz(theta_i + q_dh) Tz(d_i) Tx(a_i) Rx(alpha_i)")
    add("Craig MDH: A_i = Tx(a_{i-1}) Rx(alpha_{i-1}) Rz(theta_i + q_dh) Tz(d_i)")
    add("prismatic 关节的 q_dh 加到 d，而不是 theta")
    add("")

    add("[URDF 串联链]")
    for index, (joint, transform, point, axis) in enumerate(
        compute_zero_records(session.chain)
    ):
        add(
            f"关节[{index}] = {joint.name}, {joint_type_display(joint.joint_type)}, {joint.parent} -> {joint.child}"
        )
        add(f"  origin_xyz = {format_vec(joint.origin_xyz)} m")
        add(f"  origin_rpy = {format_vec(joint.origin_rpy)} rad")
        add(f"  zero_origin_in_base = {format_vec(point)} m")
        add(
            f"  axis_local = {format_vec(joint.axis) if axis is not None else '不适用'}"
        )
        add(
            f"  axis_in_base_zero = {format_vec(axis) if axis is not None else '不适用'}"
        )
        if joint.joint_type in {"revolute", "continuous"}:
            add(
                f"  limit = [{format_angle(joint.limit.lower)}, {format_angle(joint.limit.upper)}]"
            )
        elif joint.joint_type == "prismatic":
            add(
                f"  limit = [{format_float(joint.limit.lower)} m, {format_float(joint.limit.upper)} m]"
            )
        else:
            add("  limit = 不适用")
        if axis is not None:
            add(f"  velocity = {format_float(joint.limit.velocity)}")
            add(f"  effort = {format_float(joint.limit.effort)}")
        add("  T_base_to_child_zero =")
        add(format_matrix(as_matrix4(transform)))
    add("")

    add("[链外附加变换]")
    add("EXTERNAL_BASE_TRANSFORM =")
    add(format_matrix(session.external_base_transform))
    add("EXTERNAL_TOOL_TRANSFORM =")
    add(format_matrix(session.external_tool_transform))
    add("")

    for convention in ("standard", "modified"):
        title = "传统 DH" if convention == "standard" else "Craig 改进 DH"
        add(f"[{title}]")
        dh_model = session.dh_models.get(convention)
        if dh_model is None:
            add("配置状态 = 未生成")
            add("")
            continue
        add("配置状态 = 已生成")
        add(f"来源 = {dh_model.source}")
        add(f"说明 = {dh_model.note}")
        add("MODEL_BASE_TRANSFORM =")
        add(format_matrix(dh_model.model_base_transform))
        add("MODEL_TOOL_TRANSFORM =")
        add(format_matrix(dh_model.model_tool_transform))
        add(
            "列 = index, joint, type, theta, d, a, alpha, q_offset, dh_sign, q_min, q_max"
        )
        for index, entry in enumerate(dh_model.entries):
            add(
                f"{index}, {entry.joint_name}, {entry.joint_type}, "
                f"{format_float(entry.theta)}, {format_float(entry.d)}, {format_float(entry.a)}, "
                f"{format_float(entry.alpha)}, {format_float(entry.q_offset)}, {format_float(entry.dh_sign)}, "
                f"{format_float(entry.q_min)}, {format_float(entry.q_max)}"
            )
        fk_result = session.fk_results.get(convention)
        if fk_result is None:
            add("FK 验证状态 = 未验证")
        else:
            add(f"FK 验证状态 = {'通过' if fk_result.passed else '未通过'}")
            add(f"FK 样本数 = {fk_result.sample_count}")
            add(f"其中边界样本数 = {fk_result.boundary_count}")
            add(f"最差位置对应 q = {format_vec(fk_result.max_position_q)}")
            add(f"最差姿态对应 q = {format_vec(fk_result.max_rotation_q)}")
            add(f"最大位置误差 = {fk_result.max_position_error_m:.12e} m")
            add(f"平均位置误差 = {fk_result.mean_position_error_m:.12e} m")
            add(f"最大姿态误差 = {fk_result.max_rotation_error_rad:.12e} rad")
            add(f"平均姿态误差 = {fk_result.mean_rotation_error_rad:.12e} rad")
        add("")

    add("[IK 交叉验证]")
    if session.ik_result is None:
        add("状态 = 未执行")
    else:
        add(f"状态 = 已执行，样本数 {session.ik_result.sample_count}")
        add(f"说明 = {session.ik_result.note}")
        for backend in session.ik_result.backend_results:
            add(
                f"{backend.backend}: success={backend.success_count}/{backend.sample_count}, "
                f"max_position={backend.max_position_residual_m:.12e} m, "
                f"max_rotation={backend.max_rotation_residual_rad:.12e} rad"
            )
    add("")

    add("[关节—执行器映射 Transmission]")
    if not session.transmission:
        add("配置状态 = 未配置")
    else:
        add(
            "列 = joint_index, joint_name, actuator_slot, actuator_id, direction, reduction, joint_zero, actuator_zero, joint_min, joint_max, actuator_min, actuator_max, actuator_unit, wrap"
        )
        for entry in session.transmission:
            add(
                f"{entry.joint_index}, {entry.joint_name}, {entry.actuator_slot}, {entry.actuator_id}, "
                f"{format_float(entry.direction)}, {format_float(entry.reduction)}, "
                f"{format_float(entry.joint_zero)}, {format_float(entry.actuator_zero)}, "
                f"{format_float(entry.joint_min)}, {format_float(entry.joint_max)}, "
                f"{format_float(entry.actuator_min)}, {format_float(entry.actuator_max)}, "
                f"{entry.actuator_unit}, {entry.wrap or '不适用'}"
            )
    add("")

    add("[配置完整性校验]")
    messages = validate_session(session)
    if not messages:
        add("通过：未发现错误或警告")
    else:
        lines.extend(messages)
    add("")
    add("[结论说明]")
    add("1. 自动 DH 是否可信，以随机 FK 对比误差为主要判据")
    add("2. IK 验证用于检查不同 FK 后端与数值求解器的一致性，不证明解析 IK 的正确性")
    add("3. 多解机械臂的 IK 关节结果可以不同，只要末端位姿残差满足阈值即可")
    add("4. Transmission direction 和零位仍需真机低速标定")
    add("")
    add(REPORT_JSON_BEGIN)
    try:
        add(json.dumps(session_to_payload(session), ensure_ascii=False, allow_nan=False, indent=2))
    except (ValueError, TypeError) as exc:
        raise ToolError(f"报告含无法编码的参数: {exc}") from exc
    add(REPORT_JSON_END)
    return "\n".join(lines) + "\n"


def payload_to_session(
    payload: Dict[str, Any], report_path: Path, *, source_path: Optional[Path] = None
) -> Session:
    if type(payload.get("report_version")) is not int or payload["report_version"] != 3:
        raise ToolError("仅支持 v3 TXT 报告")
    if source_path is None:
        source_path = Path(str(payload.get("source_urdf", ""))).expanduser()
        if not source_path.is_file():
            if not sys.stdin.isatty():
                raise ToolError("报告中的 URDF 不存在，请用 --urdf 指定原文件")
            source_path = Path(prompt_text("请输入原 URDF 路径")).expanduser()
    model = parse_urdf(source_path)
    expected_hash = payload.get("source_sha256")
    if expected_hash and expected_hash != model.source_sha256:
        raise ToolError("报告与所选 URDF 的 SHA-256 不一致，请提供匹配的原文件")
    base_link = str(payload.get("base_link", ""))
    tcp_link = str(payload.get("tcp_link", ""))
    chain = find_joint_chain(model, base_link, tcp_link)
    session = Session(
        model=model,
        base_link=base_link,
        tcp_link=tcp_link,
        chain=chain,
        external_base_transform=payload.get("external_base_transform", identity4()),
        external_tool_transform=payload.get("external_tool_transform", identity4()),
        loaded_report_path=report_path,
    )
    for convention, data in payload.get("dh_models", {}).items():
        entries = [DhEntry(**entry) for entry in data.get("entries", [])]
        session.dh_models[convention] = DhModel(
            convention=data.get("convention", convention),
            entries=entries,
            model_base_transform=data.get("model_base_transform", identity4()),
            model_tool_transform=data.get("model_tool_transform", identity4()),
            source=data.get("source", "REPORT"),
            generated_at=data.get("generated_at", ""),
            note=data.get("note", ""),
        )
    mapping = payload.get("transmission", [])
    if "transmission_extended" in payload:
        if mapping:
            raise ToolError("报告同时包含旧映射和扩展映射，无法确定使用哪一份")
        mapping = payload["transmission_extended"]
    session.transmission = [TransmissionEntry(**entry) for entry in mapping]
    for row in session.transmission:
        if (any(type(value) is not int for value in
                (row.joint_index, row.actuator_id, row.actuator_slot))
                or any(type(value) not in (int, float) for value in
                       (row.direction, row.reduction, row.joint_zero, row.actuator_zero,
                        row.actuator_min, row.actuator_max))):
            raise ToolError("报告中的执行器参数类型不正确")
    as_rigid_transform(session.external_base_transform)
    as_rigid_transform(session.external_tool_transform)
    for convention, dh in session.dh_models.items():
        if convention != dh.convention:
            raise ToolError("报告内的模型约定不一致")
        check_model_geometry(session, dh)
    return session


def _strict_object(items: List[Tuple[str, Any]]) -> Dict[str, Any]:
    result: Dict[str, Any] = {}
    for key, value in items:
        if key in result:
            raise ToolError(f"报告 JSON 字段重复: {key}")
        result[key] = value
    return result


def _report_payload(path: Path) -> Dict[str, Any]:
    text = path.read_text(encoding="utf-8")
    pattern = re.escape(REPORT_JSON_BEGIN) + r"\s*(\{.*?\})\s*" + re.escape(REPORT_JSON_END)
    matches = re.findall(pattern, text, flags=re.DOTALL)
    if len(matches) != 1:
        raise ToolError("TXT 应包含唯一的 v3 机读 JSON")
    data = json.loads(
        matches[0], object_pairs_hook=_strict_object,
        parse_constant=lambda value: parse_float(value, "JSON"),
        parse_float=lambda value: parse_float(value, "JSON"),
    )
    if not isinstance(data, dict):
        raise ToolError("报告 JSON 须为对象")
    return data


def load_report(path: Path, *, source_path: Optional[Path] = None) -> Session:
    """旧报告只提供参数，验证结论由当前程序从原始 URDF 重算"""
    try:
        session = payload_to_session(_report_payload(path), path.resolve(), source_path=source_path)
        if not session.dh_models:
            raise ToolError("报告中没有 DH/MDH 模型")
        for model in session.dh_models.values():
            validate_fk_model(session, model)
        return session
    except (OSError, ValueError, TypeError, KeyError, ArithmeticError, AttributeError) as exc:
        raise ToolError(f"无法读取 v3 报告: {exc}") from exc


def write_report(session: Session, path: Path, *, overwrite: bool = False) -> Path:
    """同目录暂存整份报告，复核来源、实际字节与回读 FK 后再发布"""
    source = ensure_model(session)
    ensure_source_unchanged(source)
    revision = session.revision
    if not session.dh_models:
        raise ToolError("请先生成 DH/MDH 模型")
    if path.resolve() == source.path:
        raise ToolError("不能覆盖 URDF 源文件")
    if path.exists() and not overwrite:
        raise ToolError("目标文件已存在，请先确认覆盖")
    for model in session.dh_models.values():
        if not validate_fk_model(session, model).passed:
            raise ToolError(f"{model.convention} 未通过 FK 验证，已取消导出")
    contents = build_report(session).encode("utf-8")
    temporary = None
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as stream:
            temporary = Path(stream.name)
            stream.write(contents)
        replay = load_report(temporary, source_path=source.path)
        if (temporary.read_bytes() != contents or not all(r.passed for r in replay.fk_results.values())
                or set(replay.dh_models) != set(session.dh_models)):
            raise ToolError("报告回读与当前模型不一致，已取消导出")
        ensure_source_unchanged(source)
        if revision != session.revision:
            raise ToolError("会话已切换，请重新导出")
        if overwrite:
            os.replace(temporary, path)
        else:
            os.link(temporary, path)
        return path
    except OSError as exc:
        raise ToolError(f"报告写入失败: {exc}") from exc
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def choose_txt_report() -> Path:
    found = discover_files(Path.cwd(), "*.txt")
    mode = prompt_choice(
        "TXT 选择方式",
        [f"从当前目录发现的 {len(found)} 个 TXT 中选择", "手动输入 TXT 路径"],
        0 if found else 1,
    )
    if mode == 0 and found:
        display = [os.path.relpath(path, Path.cwd()) for path in found]
        return found[prompt_choice("选择报告", display)]
    return Path(os.path.expanduser(prompt_text("TXT 报告路径")))


def menu_load_report_and_validate(current_session: Session) -> Session:
    print_header("加载已有 TXT，与 URDF 重新比较")
    report_path = choose_txt_report()
    loaded = load_report(report_path)
    print(f"已加载报告: {report_path.resolve()}")
    print(f"URDF: {loaded.model.path if loaded.model else '未知'}")
    print(f"链: {loaded.base_link} -> {loaded.tcp_link}")
    print(f"DH 模型: {', '.join(loaded.dh_models) if loaded.dh_models else '无'}")
    if not loaded.dh_models:
        raise ToolError("报告中没有 DH/MDH 模型")
    menu_validate_current(loaded)
    if prompt_yes_no("是否将该报告配置载入主会话继续编辑", True):
        return loaded
    return current_session


def menu_export(session: Session, default_output: Optional[Path] = None) -> Path:
    model = ensure_model(session)
    ensure_chain(session)
    print_header("导出 TXT 报告")
    if not session.dh_models:
        if prompt_yes_no("尚未生成 DH/MDH，是否现在自动生成", True):
            menu_auto_generate_dh(session)
        else:
            raise ToolError("未生成 DH/MDH，取消导出")
    suggested = default_output or model.path.with_name(f"{model.path.stem}_model.txt")
    output = Path(
        os.path.expanduser(prompt_text("输出 TXT 路径", str(suggested)))
    ).resolve()
    if output.suffix.lower() != ".txt":
        output = output.with_suffix(".txt")
    overwrite = output.exists()
    if overwrite and not prompt_yes_no(f"文件已存在，覆盖 {output}", False):
        raise ToolError("已取消导出")
    write_report(session, output, overwrite=overwrite)
    print(f"已导出并回读验证 TXT 报告: {output}")
    return output


def export_mcu(
    session: Session, convention: str, path: Path, *, confirmed: bool = False,
    budget: Optional[Dict[str, float]] = None, overwrite: bool = False,
) -> None:
    path = path.expanduser()
    if path.resolve() == ensure_model(session).path:
        raise ToolError("不能覆盖 URDF 源文件")
    path.parent.mkdir(parents=True, exist_ok=True)
    result = mcu_module().export_bundle(
        session, convention, path, confirmed=confirmed, budget=budget, overwrite=overwrite
    )
    single = result["validation"]["float32"]
    kind = "含标定映射" if confirmed else "仅含几何参数"
    print(f"已导出并回读验证 {convention} 模型包，{kind}: {path}")
    print(
        f"单精度仿真 {single['sample_count']} 组，最大位置差 {single['max_position_error_m']:.6g} m，"
        f"最大姿态差 {single['max_rotation_error_rad']:.6g} rad"
    )
    print("未在目标板上验证")


def menu_export_mcu(session: Session) -> None:
    ensure_chain(session)
    choice = prompt_choice("导出约定", ["标准 DH", "Craig MDH", "原生轴链"], 0)
    convention = mcu_module().CONVENTIONS[choice]
    confirmed = False
    if session.transmission:
        errors = mcu_module().transmission_errors(session)
        if errors:
            print("映射尚未就绪，本次仅导出几何参数")
            for error in errors:
                print(f"  {error}")
        else:
            show_transmission(session)
            confirmed = prompt_yes_no("已逐轴实测并核对全部映射，确认随包导出", False)
    budget = None
    if prompt_yes_no("设置单精度误差预算", False):
        budget = {
            "position_m": prompt_float("最大位置差，单位 m"),
            "rotation_rad": prompt_float("最大姿态差，单位 rad"),
        }
    default = f"{ensure_model(session).path.stem}_{convention}.zip"
    path = Path(prompt_text("输出模型包路径", default)).expanduser()
    if path.suffix.lower() != ".zip":
        path = path.with_suffix(".zip")
    overwrite = path.exists()
    if overwrite and not prompt_yes_no(f"文件已存在，覆盖 {path}", False):
        raise ToolError("已取消导出")
    export_mcu(session, convention, path, confirmed=confirmed, budget=budget, overwrite=overwrite)


# ========================= 菜单与命令行 =========================


def session_summary(session: Session) -> None:
    print_header("当前配置摘要")
    if session.model is None:
        print("URDF: 未加载")
        return
    print(f"URDF: {session.model.path}")
    print(f"机器人名称: {session.model.robot_name}")
    print(f"关节链: {session.base_link or '未配置'} -> {session.tcp_link or '未配置'}")
    print(f"joint 总数（含 fixed）: {len(session.chain)}")
    print(f"主动自由度 DOF: {len(session.active_joints)}")
    print("DH 模型:", ", ".join(session.dh_models) if session.dh_models else "未生成")
    print(
        "FK 验证:",
        (
            ", ".join(
                f"{name}={'通过' if result.passed else '未通过'}"
                for name, result in session.fk_results.items()
            )
            if session.fk_results
            else "未验证"
        ),
    )
    print("IK 验证:", "已执行" if session.ik_result is not None else "未执行")
    print("Transmission:", "已配置" if session.transmission else "未配置")
    if session.loaded_report_path is not None:
        print(f"当前配置来自报告: {session.loaded_report_path}")


def main_menu(session: Session, default_output: Optional[Path] = None) -> int:
    while True:
        print_header("URDF 机械臂 DH/MDH 自动生成与验证工具")
        session_summary(session)
        options = [
            "选择/重新加载 URDF",
            "配置 base_link / tcp_link",
            "查看 URDF 关节链与零位轴线",
            "从 URDF 自动生成传统 DH / 改进 DH",
            "查看或手工修正 DH/MDH",
            "验证当前 URDF 与 DH/MDH 的 FK/IK 误差",
            "选择已有 TXT 报告并与 URDF 重新比较",
            "配置关节—执行器映射 Transmission",
            "配置链外附加 base/tool transform",
            "校验当前配置完整性",
            "导出 TXT 报告",
            "退出",
            "导出 MCU 模型包与 C99 源码",
        ]
        choice = prompt_choice("主菜单", options)
        try:
            if choice == 0:
                menu_select_urdf(session)
            elif choice == 1:
                menu_configure_chain(session)
            elif choice == 2:
                show_chain(session)
            elif choice == 3:
                menu_auto_generate_dh(session)
            elif choice == 4:
                menu_view_or_edit_dh(session)
            elif choice == 5:
                menu_validate_current(session)
            elif choice == 6:
                session = menu_load_report_and_validate(session)
            elif choice == 7:
                menu_transmission(session)
            elif choice == 8:
                menu_external_transforms(session)
            elif choice == 9:
                show_validation(session)
            elif choice == 10:
                menu_export(session, default_output)
            elif choice == 12:
                menu_export_mcu(session)
            else:
                return 0
        except (ToolError, OSError) as exc:
            print(f"\n{ERROR_PREFIX} {exc}")
        except KeyboardInterrupt:
            print("\n操作已取消")


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="URDF 自动生成 DH/MDH、FK/IK 验证与 TXT 导出工具"
    )
    parser.add_argument("--urdf", type=Path, help="启动时预加载 URDF")
    parser.add_argument("--output", type=Path, help="导出时建议的 TXT 路径")
    parser.add_argument("--report", type=Path, help="启动时加载 v3 TXT 报告")
    parser.add_argument("--base", help="选择基座 link")
    parser.add_argument("--tip", help="选择工具中心点 link")
    parser.add_argument("--convention", choices=("standard", "modified", "native"),
                        help="MCU 导出约定，默认为 standard")
    parser.add_argument("--export-mcu", type=Path, metavar="MODEL.zip",
                        help="非交互导出几何模型包，执行器映射需在菜单中单独确认")
    parser.add_argument("--overwrite", action="store_true", help="允许覆盖已存在的 MCU 模型包")
    args = parser.parse_args(argv)
    if (args.base is None) != (args.tip is None):
        parser.error("--base 和 --tip 必须同时提供")
    if args.base is not None and (args.urdf is None or args.report is not None):
        parser.error("请使用 --urdf 选链，--report 沿用报告中的链")
    if args.export_mcu and args.output:
        parser.error("--output 仅用于交互式 TXT 导出，请在 --export-mcu 后指定 ZIP 文件")
    if args.export_mcu and not args.report and not (args.urdf and args.base and args.tip):
        parser.error("--export-mcu 需要 --urdf --base --tip 或 --report")
    if not args.export_mcu and (args.convention or args.overwrite):
        parser.error("--convention 和 --overwrite 仅可用于 --export-mcu")
    return args


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = parse_args(argv)
    session = Session()
    try:
        if args.report is not None:
            session = load_report(args.report, source_path=args.urdf)
            print(f"已加载 TXT 报告: {args.report.resolve()}")
        elif args.urdf is not None:
            session.model = parse_urdf(args.urdf)
            print(f"已预加载 URDF: {session.model.path}")
            if args.base is not None:
                select_chain(session, args.base, args.tip)
        if args.export_mcu:
            export_mcu(session, args.convention or "standard", args.export_mcu,
                       overwrite=args.overwrite)
            return 0
        return main_menu(session, args.output)
    except (ToolError, OSError) as exc:
        print(f"{ERROR_PREFIX} {exc}", file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print("\n已退出")
        return 130


if __name__ == "__main__":
    # 避免 MCU 导出模块再次加载当前文件，导致 ToolError 和数据类标识不同
    sys.modules[__spec__.name if __spec__ else "urdf_model_tool"] = sys.modules[__name__]
    raise SystemExit(main())
