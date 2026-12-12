#!/usr/bin/env python3
"""
DH / MDH 机械臂可视化工具

特点
1. 直接读取 urdf_model_tool.py 导出的 TXT 报告中的机读 JSON
2. 支持传统 DH 与 Craig 改进 DH
3. 支持终端手动输入 DH/MDH 参数
4. 通过鼠标滑块或键盘实时修改 q_joint
5. 显示 TCP 位置、RPY、OpenGL Renderer，以及当前关节值

依赖
    python3 -m pip install numpy 'pyglet>=2,<3'

运行
    python3 dh_visualizer.py --report report.txt
    python3 dh_visualizer.py --report report.txt --model modified
    python3 dh_visualizer.py --manual
    python3 dh_visualizer.py --self-test

操作
- 左侧拖动鼠标：旋转视角，向上拖动时视角向上抬
- 左侧滚轮：缩放
- 右侧拖动滑块：修改关节角或位移
- 上/下：选择关节
- 左/右：调整选中关节，Shift 为细调
- Home：全部回零
- M：全部置于限位中点
- C：快速全选/全不选坐标系
- R：复位视角
- S：截图
- Esc：退出
"""

from __future__ import annotations

import argparse
import ctypes
import json
import math
import os
import sys
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

try:
    import numpy as np
except ImportError as exc:
    raise SystemExit(
        "缺少 numpy，请执行: python3 -m pip install numpy 'pyglet>=2,<3'"
    ) from exc

Matrix4 = List[List[float]]
REPORT_JSON_BEGIN = "[机读配置 JSON 开始]"
REPORT_JSON_END = "[机读配置 JSON 结束]"
REVOLUTE_TYPES = {"revolute", "continuous"}
SUPPORTED_TYPES = {"revolute", "continuous", "prismatic"}
EPS = 1e-12


class VisualizerError(RuntimeError):
    """可直接显示给用户的错误"""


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
    source: str = "MANUAL"
    note: str = ""


@dataclass
class VisualizerConfig:
    models: Dict[str, DhModel]
    external_base_transform: Matrix4 = field(default_factory=lambda: identity4())
    external_tool_transform: Matrix4 = field(default_factory=lambda: identity4())
    robot_name: str = "未命名机械臂"
    source_description: str = "手动输入"


@dataclass
class SliderGeometry:
    index: int
    x0: float
    x1: float
    y: float
    knob_x: float
    lower_display: float
    upper_display: float


@dataclass
class ButtonGeometry:
    name: str
    x: float
    y: float
    width: float
    height: float


# ========================= 运动学 =========================


def identity4() -> Matrix4:
    return [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def as_transform(value: Any, field_name: str) -> np.ndarray:
    array = np.asarray(value, dtype=float)
    if array.shape != (4, 4):
        raise VisualizerError(f"{field_name} 必须是 4x4 齐次变换矩阵")
    if not np.all(np.isfinite(array)):
        raise VisualizerError(f"{field_name} 存在非有限数")
    rotation = array[:3, :3]
    if (not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-9, rtol=0)
            or np.linalg.det(rotation) <= 0):
        raise VisualizerError(f"{field_name} 的旋转部分必须为右手正交矩阵")
    if not np.allclose(array[3, :], [0.0, 0.0, 0.0, 1.0], atol=1e-9, rtol=0):
        raise VisualizerError(f"{field_name} 最后一行应为 [0, 0, 0, 1]")
    return array


def tx(value: float) -> np.ndarray:
    transform = np.eye(4)
    transform[0, 3] = value
    return transform


def tz(value: float) -> np.ndarray:
    transform = np.eye(4)
    transform[2, 3] = value
    return transform


def rx(value: float) -> np.ndarray:
    c, s = math.cos(value), math.sin(value)
    transform = np.eye(4)
    transform[:3, :3] = [
        [1.0, 0.0, 0.0],
        [0.0, c, -s],
        [0.0, s, c],
    ]
    return transform


def ry(value: float) -> np.ndarray:
    c, s = math.cos(value), math.sin(value)
    transform = np.eye(4)
    transform[:3, :3] = [
        [c, 0.0, s],
        [0.0, 1.0, 0.0],
        [-s, 0.0, c],
    ]
    return transform


def rz(value: float) -> np.ndarray:
    c, s = math.cos(value), math.sin(value)
    transform = np.eye(4)
    transform[:3, :3] = [
        [c, -s, 0.0],
        [s, c, 0.0],
        [0.0, 0.0, 1.0],
    ]
    return transform


def xyz_rpy_transform(xyz: Sequence[float], rpy: Sequence[float]) -> Matrix4:
    transform = rz(float(rpy[2])) @ ry(float(rpy[1])) @ rx(float(rpy[0]))
    transform[:3, 3] = np.asarray(xyz, dtype=float)
    return transform.tolist()


def standard_transform(entry: DhEntry, q_joint: float) -> np.ndarray:
    if entry.joint_type in REVOLUTE_TYPES:
        theta_value = entry.theta + entry.q_offset + entry.dh_sign * q_joint
        d_value = entry.d
    elif entry.joint_type == "prismatic":
        theta_value = entry.theta
        d_value = entry.d + entry.q_offset + entry.dh_sign * q_joint
    else:
        raise VisualizerError(f"不支持的 joint 类型: {entry.joint_type}")
    return rz(theta_value) @ tz(d_value) @ tx(entry.a) @ rx(entry.alpha)


def modified_transform(entry: DhEntry, q_joint: float) -> np.ndarray:
    if entry.joint_type in REVOLUTE_TYPES:
        theta_value = entry.theta + entry.q_offset + entry.dh_sign * q_joint
        d_value = entry.d
    elif entry.joint_type == "prismatic":
        theta_value = entry.theta
        d_value = entry.d + entry.q_offset + entry.dh_sign * q_joint
    else:
        raise VisualizerError(f"不支持的 joint 类型: {entry.joint_type}")
    return tx(entry.a) @ rx(entry.alpha) @ rz(theta_value) @ tz(d_value)


def forward_kinematics(
    config: VisualizerConfig,
    model: DhModel,
    q_values: Sequence[float],
) -> Tuple[List[np.ndarray], np.ndarray]:
    if len(q_values) != len(model.entries):
        raise VisualizerError(
            f"关节变量数量应为 {len(model.entries)}，实际为 {len(q_values)}"
        )

    current = as_transform(
        config.external_base_transform, "external_base_transform"
    ) @ as_transform(model.model_base_transform, "model_base_transform")
    frames: List[np.ndarray] = [current.copy()]

    for entry, q_value in zip(model.entries, q_values):
        if model.convention == "standard":
            current = current @ standard_transform(entry, float(q_value))
        elif model.convention == "modified":
            current = current @ modified_transform(entry, float(q_value))
        else:
            raise VisualizerError(f"未知 DH convention: {model.convention}")
        frames.append(current.copy())

    tcp = (
        current
        @ as_transform(model.model_tool_transform, "model_tool_transform")
        @ as_transform(config.external_tool_transform, "external_tool_transform")
    )
    return frames, tcp


def frame_names(model: DhModel) -> List[str]:
    """DH 表的行末帧不一定在同序号的物理关节轴上"""
    prefix = "DH" if model.convention == "standard" else "MDH"
    return [f"{prefix} {index}" for index in range(len(model.entries) + 1)]


def matrix_to_rpy_zyx(rotation: np.ndarray) -> Tuple[float, float, float]:
    sy = math.hypot(float(rotation[0, 0]), float(rotation[1, 0]))
    singular = sy < 1e-9
    if not singular:
        roll = math.atan2(float(rotation[2, 1]), float(rotation[2, 2]))
        pitch = math.atan2(-float(rotation[2, 0]), sy)
        yaw = math.atan2(float(rotation[1, 0]), float(rotation[0, 0]))
    else:
        roll = math.atan2(-float(rotation[1, 2]), float(rotation[1, 1]))
        pitch = math.atan2(-float(rotation[2, 0]), sy)
        yaw = 0.0
    return roll, pitch, yaw


def joint_bounds(entry: DhEntry) -> Tuple[float, float]:
    if entry.q_min is not None and entry.q_max is not None:
        lower, upper = float(entry.q_min), float(entry.q_max)
    elif entry.joint_type == "prismatic":
        lower, upper = -0.1, 0.1
    else:
        lower, upper = -math.pi, math.pi
    if upper < lower:
        lower, upper = upper, lower
    if upper - lower < EPS:
        lower -= 1e-3
        upper += 1e-3
    return lower, upper


def default_joint_value(entry: DhEntry) -> float:
    lower, upper = joint_bounds(entry)
    if lower <= 0.0 <= upper:
        return 0.0
    return 0.5 * (lower + upper)


# ========================= 报告解析与手工输入 =========================


def optional_float(value: Any) -> Optional[float]:
    if value is None:
        return None
    return float(value)


def parse_report(path: Path) -> VisualizerConfig:
    if not path.is_file():
        raise VisualizerError(f"TXT 报告不存在: {path}")
    text = path.read_text(encoding="utf-8")
    begin = text.find(REPORT_JSON_BEGIN)
    end = text.find(REPORT_JSON_END)
    if begin < 0 or end < 0 or end <= begin:
        raise VisualizerError(
            "该 TXT 不含机读配置 JSON，请使用新版 urdf_model_tool.py 重新导出"
        )
    json_text = text[begin + len(REPORT_JSON_BEGIN) : end].strip()
    try:
        payload = json.loads(json_text)
    except json.JSONDecodeError as exc:
        raise VisualizerError(f"TXT 中的机读 JSON 无法解析: {exc}") from exc

    models: Dict[str, DhModel] = {}
    raw_models = payload.get("dh_models", {})
    if not isinstance(raw_models, dict):
        raise VisualizerError("报告 dh_models 字段格式错误")

    for key, raw_model in raw_models.items():
        if not isinstance(raw_model, dict):
            continue
        convention = str(raw_model.get("convention", key))
        if convention not in {"standard", "modified"}:
            continue
        entries: List[DhEntry] = []
        for raw_entry in raw_model.get("entries", []):
            joint_type = str(raw_entry.get("joint_type", "revolute"))
            if joint_type not in SUPPORTED_TYPES:
                raise VisualizerError(f"模型包含暂不支持的关节类型: {joint_type}")
            entries.append(
                DhEntry(
                    joint_name=str(
                        raw_entry.get("joint_name", f"joint{len(entries) + 1}")
                    ),
                    joint_type=joint_type,
                    theta=float(raw_entry.get("theta", 0.0)),
                    d=float(raw_entry.get("d", 0.0)),
                    a=float(raw_entry.get("a", 0.0)),
                    alpha=float(raw_entry.get("alpha", 0.0)),
                    q_offset=float(raw_entry.get("q_offset", 0.0)),
                    dh_sign=float(raw_entry.get("dh_sign", 1.0)),
                    q_min=optional_float(raw_entry.get("q_min")),
                    q_max=optional_float(raw_entry.get("q_max")),
                )
            )
        if entries:
            models[convention] = DhModel(
                convention=convention,
                entries=entries,
                model_base_transform=raw_model.get("model_base_transform", identity4()),
                model_tool_transform=raw_model.get("model_tool_transform", identity4()),
                source=str(raw_model.get("source", "REPORT")),
                note=str(raw_model.get("note", "")),
            )

    if not models:
        raise VisualizerError("该报告没有已生成的传统 DH 或 MDH 模型")

    return VisualizerConfig(
        models=models,
        external_base_transform=payload.get("external_base_transform", identity4()),
        external_tool_transform=payload.get("external_tool_transform", identity4()),
        robot_name=str(payload.get("robot_name", "未命名机械臂")),
        source_description=str(path.resolve()),
    )


def prompt_text(prompt: str, default: Optional[str] = None) -> str:
    suffix = f" [{default}]" if default is not None else ""
    while True:
        value = input(f"{prompt}{suffix}: ").strip()
        if value:
            return value
        if default is not None:
            return default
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
    prompt: str,
    default: Optional[float] = None,
    allow_none: bool = False,
) -> Optional[float]:
    default_text = None if default is None else f"{default:.12g}"
    while True:
        suffix = f" [{default_text}]" if default_text is not None else ""
        raw = input(f"{prompt}{suffix}: ").strip()
        if not raw:
            if default is not None:
                return default
            if allow_none:
                return None
            print("输入不能为空")
            continue
        try:
            value = float(raw)
        except ValueError:
            print("请输入有效浮点数")
            continue
        if not math.isfinite(value):
            print("请输入有限数")
            continue
        return value


def prompt_choice(
    title: str,
    options: Sequence[str],
    default_index: Optional[int] = None,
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


def discover_reports(directory: Path, limit: int = 200) -> List[Path]:
    result: List[Path] = []
    try:
        for path in directory.rglob("*.txt"):
            if path.is_file():
                result.append(path.resolve())
                if len(result) >= limit:
                    break
    except OSError:
        pass
    return sorted(result, key=lambda item: str(item))


def choose_report() -> Path:
    found = discover_reports(Path.cwd())
    mode = prompt_choice(
        "TXT 报告选择方式",
        [f"从当前目录发现的 {len(found)} 个 TXT 中选择", "手动输入路径"],
        0 if found else 1,
    )
    if mode == 0 and found:
        display = [os.path.relpath(path, Path.cwd()) for path in found]
        return found[prompt_choice("选择 TXT 报告", display)]
    return Path(os.path.expanduser(prompt_text("TXT 报告路径"))).resolve()


def input_xyz_rpy_transform(name: str) -> Matrix4:
    print(f"\n配置 {name}")
    if not prompt_yes_no("是否输入非单位变换", False):
        return identity4()
    x = float(prompt_float("x（m）", 0.0))
    y = float(prompt_float("y（m）", 0.0))
    z = float(prompt_float("z（m）", 0.0))
    roll = float(prompt_float("roll", 0.0))
    pitch = float(prompt_float("pitch", 0.0))
    yaw = float(prompt_float("yaw", 0.0))
    unit = prompt_choice("RPY 角度单位", ["degree", "rad"], 0)
    if unit == 0:
        roll, pitch, yaw = map(math.radians, (roll, pitch, yaw))
    return xyz_rpy_transform((x, y, z), (roll, pitch, yaw))


def manual_config() -> VisualizerConfig:
    print("\n" + "=" * 72)
    print("手动输入 DH/MDH 模型")
    print("=" * 72)
    robot_name = prompt_text("机器人名称", "Manual-Arm")
    convention_index = prompt_choice(
        "DH convention",
        ["标准 DH", "Craig 改进 DH"],
        0,
    )
    convention = "standard" if convention_index == 0 else "modified"
    angle_unit = prompt_choice("角度输入单位", ["degree", "rad"], 0)
    dof = prompt_int("主动关节数 DOF", 6, 1, 16)

    def angle_input(prompt: str, default_rad: float = 0.0) -> float:
        default_value = math.degrees(default_rad) if angle_unit == 0 else default_rad
        value = float(prompt_float(prompt, default_value))
        return math.radians(value) if angle_unit == 0 else value

    entries: List[DhEntry] = []
    for index in range(dof):
        print(f"\n关节 {index + 1}/{dof}")
        joint_name = prompt_text("joint 名称", f"joint{index + 1}")
        joint_type_choice = prompt_choice(
            "joint 类型",
            ["revolute 旋转", "prismatic 移动", "continuous 连续旋转"],
            0,
        )
        joint_type = ["revolute", "prismatic", "continuous"][joint_type_choice]
        theta = angle_input("theta")
        d_value = float(prompt_float("d（m）", 0.0))
        a_value = float(prompt_float("a（m）", 0.0))
        alpha = angle_input("alpha")
        if joint_type in REVOLUTE_TYPES:
            q_offset = angle_input("q_offset")
        else:
            q_offset = float(prompt_float("q_offset（m）", 0.0))
        while True:
            dh_sign = float(prompt_float("dh_sign（+1/-1）", 1.0))
            if dh_sign in {-1.0, 1.0}:
                break
            print("dh_sign 只能为 +1 或 -1")

        if joint_type in REVOLUTE_TYPES:
            default_min = -180.0 if angle_unit == 0 else -math.pi
            default_max = 180.0 if angle_unit == 0 else math.pi
            q_min_raw = float(prompt_float("q_min", default_min))
            q_max_raw = float(prompt_float("q_max", default_max))
            q_min = math.radians(q_min_raw) if angle_unit == 0 else q_min_raw
            q_max = math.radians(q_max_raw) if angle_unit == 0 else q_max_raw
        else:
            q_min = float(prompt_float("q_min（m）", -0.1))
            q_max = float(prompt_float("q_max（m）", 0.1))

        entries.append(
            DhEntry(
                joint_name=joint_name,
                joint_type=joint_type,
                theta=theta,
                d=d_value,
                a=a_value,
                alpha=alpha,
                q_offset=q_offset,
                dh_sign=dh_sign,
                q_min=min(q_min, q_max),
                q_max=max(q_min, q_max),
            )
        )

    model = DhModel(
        convention=convention,
        entries=entries,
        model_base_transform=input_xyz_rpy_transform("MODEL_BASE_TRANSFORM"),
        model_tool_transform=input_xyz_rpy_transform("MODEL_TOOL_TRANSFORM"),
        source="MANUAL_INPUT",
        note="由 dh_visualizer.py 终端手动输入",
    )
    return VisualizerConfig(
        models={convention: model},
        external_base_transform=input_xyz_rpy_transform("EXTERNAL_BASE_TRANSFORM"),
        external_tool_transform=input_xyz_rpy_transform("EXTERNAL_TOOL_TRANSFORM"),
        robot_name=robot_name,
        source_description="手动输入",
    )


def select_model(config: VisualizerConfig, requested: Optional[str]) -> DhModel:
    if requested is not None:
        if requested not in config.models:
            available = ", ".join(config.models)
            raise VisualizerError(f"报告不含 {requested} 模型，可用模型: {available}")
        return config.models[requested]

    conventions = list(config.models)
    if len(conventions) == 1:
        return config.models[conventions[0]]
    names = [
        "标准 DH" if item == "standard" else "Craig 改进 DH"
        for item in conventions
    ]
    choice = prompt_choice(
        "选择要可视化的模型", names, 1 if "modified" in conventions else 0
    )
    return config.models[conventions[choice]]


# ========================= OpenGL 视图 =========================


def run_opengl_viewer(
    config: VisualizerConfig,
    model: DhModel,
    width: int,
    height: int,
    no_vsync: bool,
) -> None:
    try:
        import pyglet
    except ImportError as exc:
        raise VisualizerError(
            "缺少 pyglet，请执行: python3 -m pip install numpy 'pyglet>=2,<3'"
        ) from exc

    # pyglet 2.x 的固定管线函数位于 gl_compat 子模块
    # 必须在导入 pyglet.gl / pyglet.window 之前关闭逐调用 glGetError 检查
    # pyglet 的 debug_gl 默认开启，固定管线 glBegin/glEnd 区间内若包装器插入
    # glGetError，会污染 OpenGL 状态并在 glEnd 处表现为 GL_INVALID_OPERATION
    pyglet.options["shadow_window"] = False
    pyglet.options["debug_gl"] = False
    pyglet.options["debug_gl_trace"] = False
    from pyglet import gl as gl_core

    try:
        from pyglet.gl import gl_compat as gl
    except ImportError as exc:
        raise VisualizerError(
            "当前 pyglet 未提供 gl_compat，请安装 pyglet 2.x："
            "python3 -m pip install --upgrade 'pyglet>=2,<3'"
        ) from exc
    from pyglet.window import key, mouse

    required_legacy_functions = (
        "glMatrixMode",
        "glLoadMatrixf",
        "glBegin",
        "glEnd",
        "glVertex3f",
        "glOrtho",
    )
    missing_legacy_functions = [
        name for name in required_legacy_functions if not hasattr(gl, name)
    ]
    if missing_legacy_functions:
        raise VisualizerError(
            "pyglet gl_compat 缺少固定管线函数: " + ", ".join(missing_legacy_functions)
        )

    try:
        requested_config = gl_core.Config(
            double_buffer=True,
            depth_size=24,
            major_version=2,
            minor_version=1,
            forward_compatible=False,
        )
        window = pyglet.window.Window(
            width=width,
            height=height,
            caption="DH/MDH OpenGL 机械臂可视化",
            resizable=True,
            vsync=not no_vsync,
            config=requested_config,
        )
    except Exception as exc:
        raise VisualizerError(
            "无法创建 OpenGL 2.1 compatibility context，请检查 Mesa/显卡驱动或是否处于不支持 OpenGL 的远程桌面环境"
        ) from exc

    # 创建窗口后立即验证 legacy immediate mode 是否真的可用
    # 这样如果驱动返回的是 Core Profile，不会等到第一帧 glEnd 才给出晦涩异常
    for _ in range(16):
        if gl.glGetError() == gl.GL_NO_ERROR:
            break
    gl.glBegin(gl.GL_LINES)
    gl.glVertex3f(0.0, 0.0, 0.0)
    gl.glVertex3f(1.0, 0.0, 0.0)
    gl.glEnd()
    legacy_test_error = gl.glGetError()
    if legacy_test_error != gl.GL_NO_ERROR:
        window.close()
        raise VisualizerError(
            "当前 OpenGL context 不允许 glBegin/glEnd 兼容管线，"
            f"错误码=0x{int(legacy_test_error):04X}，请确认创建的是 Compatibility Profile"
        )

    class Viewer:
        PANEL_MIN = 330
        PANEL_MAX = 430

        def __init__(self) -> None:
            self.q_values = [default_joint_value(entry) for entry in model.entries]
            self.frames: List[np.ndarray] = []
            self.tcp = np.eye(4)
            self.joint_points = np.zeros((1, 3))
            # 场景中心和显示尺度只在模型载入时计算一次
            # 后续修改关节角不会重新缩放网格或改变相机观察中心
            self.center = np.zeros(3)
            self.model_span = 0.5
            self.projection_matrix = np.eye(4, dtype=float)
            self.view_matrix = np.eye(4, dtype=float)

            # 每个坐标系独立控制显示，world 表示固定世界原点坐标系
            self.frame_menu_open = False
            self.frame_visibility: Dict[str, bool] = {"world": True, "tcp": True}
            for frame_index in range(len(model.entries) + 1):
                self.frame_visibility[f"frame_{frame_index}"] = True
            self.selected_joint = 0
            self.active_slider: Optional[int] = None
            self.dragging_camera = False
            self.last_mouse = (0, 0)
            # scroll_offset 是当前实际滚动位置，scroll_target 是滚轮输入后的目标位置
            # 二者分离后使用轻量插值，避免离散滚轮事件造成菜单跳动
            self.scroll_offset = 0.0
            self.scroll_target = 0.0

            self.camera_yaw = math.radians(-55.0)
            self.camera_pitch = math.radians(25.0)
            self.camera_distance = 1.0

            self.slider_geometry: List[SliderGeometry] = []
            self.button_geometry: List[ButtonGeometry] = []
            self.labels: Dict[str, Any] = {}
            self.used_label_keys: set[str] = set()
            self.status = "就绪"
            self.opengl_info = self._read_opengl_info()
            self.font_name = self._choose_font(pyglet)
            self._recompute()
            self._initialize_static_scene_bounds()
            self.camera_distance = self.model_span * 2.6

        def _frame_items(self) -> List[Tuple[str, str]]:
            """返回可独立开关的坐标系列表"""
            items: List[Tuple[str, str]] = [("world", "世界原点")]
            items.extend(
                (f"frame_{index}", name) for index, name in enumerate(frame_names(model))
            )
            items.append(("tcp", "TCP"))
            return items

        def _set_all_frames_visible(self, visible: bool) -> None:
            for key_name, _ in self._frame_items():
                self.frame_visibility[key_name] = visible
            self.status = "已显示全部坐标系" if visible else "已隐藏全部坐标系"
            window.invalid = True

        def _toggle_all_frames(self) -> None:
            any_visible = any(
                self.frame_visibility.get(key_name, False)
                for key_name, _ in self._frame_items()
            )
            self._set_all_frames_visible(not any_visible)

        def _choose_font(self, pyglet_module: Any) -> str:
            candidates = [
                "Noto Sans CJK SC",
                "WenQuanYi Zen Hei",
                "Source Han Sans SC",
                "Microsoft YaHei",
                "Arial Unicode MS",
                "DejaVu Sans",
            ]
            for name in candidates:
                try:
                    if pyglet_module.font.have_font(name):
                        return name
                except Exception:
                    continue
            return "sans-serif"

        def _gl_string(self, token: int) -> str:
            raw = gl.glGetString(token)
            if not raw:
                return "未知"
            try:
                value = ctypes.cast(raw, ctypes.c_char_p).value
                return value.decode("utf-8", errors="replace") if value else "未知"
            except Exception:
                return "未知"

        def _read_opengl_info(self) -> str:
            return (
                f"{self._gl_string(gl.GL_VENDOR)} | "
                f"{self._gl_string(gl.GL_RENDERER)} | "
                f"OpenGL {self._gl_string(gl.GL_VERSION)}"
            )

        def panel_width(self) -> int:
            return int(min(self.PANEL_MAX, max(self.PANEL_MIN, window.width * 0.31)))

        def view_width(self) -> int:
            return max(240, window.width - self.panel_width())

        def _recompute(self, reset_camera: bool = False) -> None:
            """只更新当前 FK 结果，不随关节姿态改变场景尺度"""
            self.frames, self.tcp = forward_kinematics(config, model, self.q_values)
            joint_points = np.asarray(
                [frame[:3, 3] for frame in self.frames], dtype=float
            )
            tcp_point = self.tcp[:3, 3]
            self.joint_points = np.vstack([joint_points, tcp_point])
            if reset_camera:
                self.camera_distance = self.model_span * 2.6
            window.invalid = True

        def _initialize_static_scene_bounds(self) -> None:
            """
            用一组固定关节样本估计机械臂工作空间包围盒

            场景中心、网格大小和滚轮缩放基准只在加载时确定，拖动关节时保持不变
            """
            lower_upper = [joint_bounds(entry) for entry in model.entries]
            midpoint = [0.5 * (lower + upper) for lower, upper in lower_upper]
            zero = [min(upper, max(lower, 0.0)) for lower, upper in lower_upper]

            samples: List[List[float]] = [list(self.q_values), zero, midpoint]
            for index, (lower, upper) in enumerate(lower_upper):
                low_pose = list(midpoint)
                high_pose = list(midpoint)
                low_pose[index] = lower
                high_pose[index] = upper
                samples.extend([low_pose, high_pose])

            # 少量固定随机样本用于覆盖多关节组合伸展姿态，只在启动时计算一次
            rng = np.random.default_rng(20260727)
            for _ in range(48):
                samples.append(
                    [float(rng.uniform(lower, upper)) for lower, upper in lower_upper]
                )

            all_points: List[np.ndarray] = []
            for q_sample in samples:
                frames, tcp = forward_kinematics(config, model, q_sample)
                all_points.extend(frame[:3, 3].copy() for frame in frames)
                all_points.append(tcp[:3, 3].copy())

            points = np.asarray(all_points, dtype=float)
            minimum = points.min(axis=0)
            maximum = points.max(axis=0)
            self.center = 0.5 * (minimum + maximum)
            self.model_span = max(float(np.max(maximum - minimum)) * 1.08, 0.15)

        def _reset_camera(self) -> None:
            self.camera_yaw = math.radians(-55.0)
            self.camera_pitch = math.radians(25.0)
            self.camera_distance = self.model_span * 2.6
            self.status = "已复位视角"
            window.invalid = True

        def _set_joint(self, index: int, value: float) -> None:
            lower, upper = joint_bounds(model.entries[index])
            self.q_values[index] = min(upper, max(lower, value))
            self.selected_joint = index
            self._recompute()

        def _set_joint_from_display(self, index: int, display_value: float) -> None:
            entry = model.entries[index]
            value = (
                math.radians(display_value)
                if entry.joint_type in REVOLUTE_TYPES
                else display_value
            )
            self._set_joint(index, value)

        def _display_value(self, index: int) -> float:
            value = self.q_values[index]
            return (
                math.degrees(value)
                if model.entries[index].joint_type in REVOLUTE_TYPES
                else value
            )

        def _display_bounds(self, index: int) -> Tuple[float, float]:
            lower, upper = joint_bounds(model.entries[index])
            if model.entries[index].joint_type in REVOLUTE_TYPES:
                return math.degrees(lower), math.degrees(upper)
            return lower, upper

        def _zero_all(self) -> None:
            for index, entry in enumerate(model.entries):
                lower, upper = joint_bounds(entry)
                self.q_values[index] = min(upper, max(lower, 0.0))
            self.status = "已切换到 q_joint=0"
            self._recompute()

        def _mid_all(self) -> None:
            for index, entry in enumerate(model.entries):
                lower, upper = joint_bounds(entry)
                self.q_values[index] = 0.5 * (lower + upper)
            self.status = "已切换到限位中点"
            self._recompute()

        def _save_screenshot(self) -> None:
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            path = Path.cwd() / f"dh_opengl_{timestamp}.png"
            pyglet.image.get_buffer_manager().get_color_buffer().save(str(path))
            self.status = f"截图已保存: {path.name}"
            print(f"截图已保存: {path}")
            window.invalid = True

        @staticmethod
        def _perspective(
            fov_deg: float, aspect: float, near: float, far: float
        ) -> np.ndarray:
            f = 1.0 / math.tan(math.radians(fov_deg) * 0.5)
            matrix = np.zeros((4, 4), dtype=np.float32)
            matrix[0, 0] = f / max(aspect, EPS)
            matrix[1, 1] = f
            matrix[2, 2] = (far + near) / (near - far)
            matrix[2, 3] = 2.0 * far * near / (near - far)
            matrix[3, 2] = -1.0
            return matrix

        @staticmethod
        def _look_at(eye: np.ndarray, target: np.ndarray, up: np.ndarray) -> np.ndarray:
            forward = target - eye
            forward /= max(float(np.linalg.norm(forward)), EPS)
            side = np.cross(forward, up)
            if float(np.linalg.norm(side)) < EPS:
                up = np.array([0.0, 1.0, 0.0], dtype=float)
                side = np.cross(forward, up)
            side /= max(float(np.linalg.norm(side)), EPS)
            true_up = np.cross(side, forward)
            matrix = np.eye(4, dtype=np.float32)
            matrix[0, :3] = side
            matrix[1, :3] = true_up
            matrix[2, :3] = -forward
            matrix[:3, 3] = -matrix[:3, :3] @ eye
            return matrix

        @staticmethod
        def _load_matrix(matrix: np.ndarray) -> None:
            values = (gl.GLfloat * 16)(*matrix.astype(np.float32).T.reshape(-1))
            gl.glLoadMatrixf(values)

        @staticmethod
        def _draw_line(a: Sequence[float], b: Sequence[float]) -> None:
            gl.glVertex3f(float(a[0]), float(a[1]), float(a[2]))
            gl.glVertex3f(float(b[0]), float(b[1]), float(b[2]))

        def _draw_grid(self) -> None:
            size = self.model_span * 1.7
            step = max(size / 10.0, 0.02)
            z = float(self.center[2] - self.model_span * 0.55)
            gl.glColor4f(0.28, 0.31, 0.35, 0.55)
            gl.glLineWidth(1.0)
            gl.glBegin(gl.GL_LINES)
            for i in range(-10, 11):
                offset = i * step
                gl.glVertex3f(
                    float(self.center[0] - size), float(self.center[1] + offset), z
                )
                gl.glVertex3f(
                    float(self.center[0] + size), float(self.center[1] + offset), z
                )
                gl.glVertex3f(
                    float(self.center[0] + offset), float(self.center[1] - size), z
                )
                gl.glVertex3f(
                    float(self.center[0] + offset), float(self.center[1] + size), z
                )
            gl.glEnd()

        def _draw_axis_arrow(
            self,
            origin: np.ndarray,
            direction: np.ndarray,
            length: float,
            color: Tuple[float, float, float],
            width_value: float,
        ) -> None:
            """使用兼容管线绘制带四棱箭头的坐标轴"""
            direction = np.asarray(direction, dtype=float)
            direction_norm = float(np.linalg.norm(direction))
            if direction_norm <= EPS or length <= EPS:
                return
            unit = direction / direction_norm
            tip = np.asarray(origin, dtype=float) + unit * length

            # 选取与轴方向不平行的参考向量，构造箭头底面的两个正交方向
            reference = np.array([0.0, 0.0, 1.0], dtype=float)
            if abs(float(unit @ reference)) > 0.88:
                reference = np.array([0.0, 1.0, 0.0], dtype=float)
            side_a = np.cross(unit, reference)
            side_a /= max(float(np.linalg.norm(side_a)), EPS)
            side_b = np.cross(unit, side_a)
            side_b /= max(float(np.linalg.norm(side_b)), EPS)

            head_length = min(
                length * 0.28, max(self.model_span * 0.035, length * 0.18)
            )
            head_radius = head_length * 0.42
            head_base = tip - unit * head_length
            head_points = (
                head_base + side_a * head_radius,
                head_base - side_a * head_radius,
                head_base + side_b * head_radius,
                head_base - side_b * head_radius,
            )

            gl.glColor3f(*color)
            gl.glLineWidth(width_value)
            gl.glBegin(gl.GL_LINES)
            self._draw_line(origin, tip)
            for head_point in head_points:
                self._draw_line(tip, head_point)
            # 补上箭头底部十字，远距离观察时箭头更明显
            self._draw_line(head_points[0], head_points[1])
            self._draw_line(head_points[2], head_points[3])
            gl.glEnd()

        def _draw_axes(
            self, transform: np.ndarray, scale: float, width_value: float = 2.0
        ) -> None:
            origin = transform[:3, 3]
            rotation = transform[:3, :3]
            colors = ((0.95, 0.2, 0.2), (0.2, 0.85, 0.3), (0.2, 0.55, 1.0))
            for axis_index, color in enumerate(colors):
                self._draw_axis_arrow(
                    origin,
                    rotation[:, axis_index],
                    scale,
                    color,
                    width_value,
                )

        def _draw_world(self) -> None:
            left_width = self.view_width()
            gl.glViewport(0, 0, left_width, window.height)
            gl.glEnable(gl.GL_DEPTH_TEST)
            gl.glDisable(gl.GL_BLEND)

            gl.glMatrixMode(gl.GL_PROJECTION)
            projection = self._perspective(
                45.0,
                left_width / max(window.height, 1),
                max(self.model_span * 0.01, 0.001),
                max(self.model_span * 30.0, 10.0),
            )
            self._load_matrix(projection)
            self.projection_matrix = projection.astype(float, copy=True)

            yaw, pitch = self.camera_yaw, self.camera_pitch
            eye = self.center + self.camera_distance * np.array(
                [
                    math.cos(pitch) * math.cos(yaw),
                    math.cos(pitch) * math.sin(yaw),
                    math.sin(pitch),
                ],
                dtype=float,
            )
            view = self._look_at(eye, self.center, np.array([0.0, 0.0, 1.0]))
            gl.glMatrixMode(gl.GL_MODELVIEW)
            self._load_matrix(view)
            self.view_matrix = view.astype(float, copy=True)

            self._draw_grid()
            if self.frame_visibility.get("world", False):
                self._draw_axes(np.eye(4), self.model_span * 0.28, 2.5)

            joint_only = np.asarray([frame[:3, 3] for frame in self.frames])
            tcp_point = self.tcp[:3, 3]

            gl.glColor3f(0.15, 0.62, 0.95)
            gl.glLineWidth(5.0)
            gl.glBegin(gl.GL_LINE_STRIP)
            for point in joint_only:
                gl.glVertex3f(float(point[0]), float(point[1]), float(point[2]))
            gl.glEnd()

            gl.glColor3f(1.0, 0.55, 0.12)
            gl.glLineWidth(3.0)
            gl.glBegin(gl.GL_LINES)
            self._draw_line(joint_only[-1], tcp_point)
            gl.glEnd()

            gl.glPointSize(10.0)
            gl.glColor3f(0.96, 0.96, 0.96)
            gl.glBegin(gl.GL_POINTS)
            for point in joint_only:
                gl.glVertex3f(float(point[0]), float(point[1]), float(point[2]))
            gl.glEnd()

            gl.glPointSize(15.0)
            gl.glColor3f(1.0, 0.78, 0.1)
            gl.glBegin(gl.GL_POINTS)
            gl.glVertex3f(float(tcp_point[0]), float(tcp_point[1]), float(tcp_point[2]))
            gl.glEnd()

            scale = max(self.model_span * 0.12, 0.025)
            for frame_index, frame in enumerate(self.frames):
                if self.frame_visibility.get(f"frame_{frame_index}", False):
                    self._draw_axes(frame, scale, 1.5)
            if self.frame_visibility.get("tcp", False):
                self._draw_axes(self.tcp, scale * 1.25, 2.2)

        def _project_world_point(
            self, point: Sequence[float]
        ) -> Optional[Tuple[float, float]]:
            """将三维世界坐标投影到左侧 OpenGL 视口的像素坐标"""
            world = np.array([float(point[0]), float(point[1]), float(point[2]), 1.0])
            clip = self.projection_matrix @ self.view_matrix @ world
            if abs(float(clip[3])) <= EPS:
                return None
            ndc = clip[:3] / clip[3]
            if float(ndc[2]) < -1.05 or float(ndc[2]) > 1.05:
                return None
            x = (float(ndc[0]) * 0.5 + 0.5) * self.view_width()
            y = (float(ndc[1]) * 0.5 + 0.5) * window.height
            if x < 0.0 or x > self.view_width() or y < 0.0 or y > window.height:
                return None
            return x, y

        def _draw_world_annotations(self) -> None:
            """绘制坐标系名称，以及 X/Y/Z 与红/绿/蓝的图例"""
            # 左上角固定图例
            legend_x = 18.0
            legend_y = window.height - 22.0
            self._label(
                "axis_legend_title",
                "坐标轴",
                legend_x,
                legend_y,
                10,
                (225, 230, 236, 255),
            )
            legend_items = [
                ("X", (242, 62, 62, 255)),
                ("Y", (58, 215, 92, 255)),
                ("Z", (62, 145, 255, 255)),
            ]
            current_x = legend_x + 58.0
            for axis_name, color in legend_items:
                self._rect(
                    current_x,
                    legend_y - 5.0,
                    10.0,
                    10.0,
                    tuple(c / 255.0 for c in color),
                )
                self._label(
                    f"axis_legend_{axis_name}",
                    axis_name,
                    current_x + 15.0,
                    legend_y,
                    10,
                    color,
                )
                current_x += 42.0

            frame_scale = max(self.model_span * 0.12, 0.025)
            for index, (frame, frame_name) in enumerate(zip(self.frames, frame_names(model))):
                if not self.frame_visibility.get(f"frame_{index}", False):
                    continue
                projected = self._project_world_point(frame[:3, 3])
                if projected is None:
                    continue
                self._label(
                    f"world_frame_name_{index}",
                    frame_name,
                    projected[0] + 6.0,
                    projected[1] + 8.0,
                    9,
                    (235, 238, 242, 255),
                )

            if self.frame_visibility.get("tcp", False):
                tcp_projected = self._project_world_point(self.tcp[:3, 3])
                if tcp_projected is not None:
                    self._label(
                        "world_tcp_name",
                        "TCP",
                        tcp_projected[0] + 7.0,
                        tcp_projected[1] + 8.0,
                        10,
                        (255, 208, 74, 255),
                    )

            # 世界原点坐标系开启时，在其三根轴末端标注 X/Y/Z
            if self.frame_visibility.get("world", False):
                world_origin = np.zeros(3, dtype=float)
                world_axis_length = self.model_span * 0.28
                axis_specs = [
                    ("X", np.array([world_axis_length, 0.0, 0.0]), (242, 62, 62, 255)),
                    ("Y", np.array([0.0, world_axis_length, 0.0]), (58, 215, 92, 255)),
                    ("Z", np.array([0.0, 0.0, world_axis_length]), (62, 145, 255, 255)),
                ]
                origin_projected = self._project_world_point(world_origin)
                if origin_projected is not None:
                    self._label(
                        "world_origin_name",
                        "世界原点",
                        origin_projected[0] + 6.0,
                        origin_projected[1] - 11.0,
                        9,
                        (220, 225, 232, 255),
                    )
                for axis_name, endpoint, color in axis_specs:
                    projected = self._project_world_point(world_origin + endpoint)
                    if projected is None:
                        continue
                    self._label(
                        f"world_axis_endpoint_{axis_name}",
                        axis_name,
                        projected[0],
                        projected[1],
                        10,
                        color,
                        "center",
                    )

        def _setup_2d(self) -> None:
            gl.glViewport(0, 0, window.width, window.height)
            gl.glDisable(gl.GL_DEPTH_TEST)
            gl.glEnable(gl.GL_BLEND)
            gl.glBlendFunc(gl.GL_SRC_ALPHA, gl.GL_ONE_MINUS_SRC_ALPHA)
            gl.glMatrixMode(gl.GL_PROJECTION)
            gl.glLoadIdentity()
            gl.glOrtho(0, window.width, 0, window.height, -1, 1)
            gl.glMatrixMode(gl.GL_MODELVIEW)
            gl.glLoadIdentity()

        @staticmethod
        def _rect(
            x: float,
            y: float,
            width_value: float,
            height_value: float,
            color: Tuple[float, float, float, float],
        ) -> None:
            gl.glColor4f(*color)
            gl.glBegin(gl.GL_QUADS)
            gl.glVertex2f(x, y)
            gl.glVertex2f(x + width_value, y)
            gl.glVertex2f(x + width_value, y + height_value)
            gl.glVertex2f(x, y + height_value)
            gl.glEnd()

        def _label(
            self,
            key_name: str,
            text: str,
            x: float,
            y: float,
            size: int = 11,
            color: Tuple[int, int, int, int] = (225, 230, 236, 255),
            anchor_x: str = "left",
        ) -> None:
            self.used_label_keys.add(key_name)
            label = self.labels.get(key_name)
            if label is None:
                label = pyglet.text.Label(
                    text,
                    font_name=self.font_name,
                    font_size=size,
                    x=x,
                    y=y,
                    color=color,
                    anchor_x=anchor_x,
                    anchor_y="center",
                )
                self.labels[key_name] = label
            else:
                label.text = text
                label.x = x
                label.y = y
                label.font_size = size
                label.color = color
                label.anchor_x = anchor_x
            label.draw()

        def _panel_max_scroll(self) -> float:
            """根据固定布局计算右侧面板最大滚动距离，不依赖当前 scroll_offset

            旧版在绘制结束时用已经加上 scroll_offset 的 status_y 反推
            content_height，导致 max_scroll 随 scroll_offset 变化，产生自反馈抖动
            """
            top = window.height - 25.0
            top -= 25.0  # 标题
            top -= 28.0  # OpenGL 信息
            top -= 20.0  # TCP xyz 到 TCP RPY
            top -= 30.0  # TCP RPY 到关节列表

            row_height = 58.0
            button_top = top - len(model.entries) * row_height - 8.0

            if self.frame_menu_open:
                button_top -= 27.0  # 坐标系菜单标题
                button_top -= len(self._frame_items()) * 27.0 + 4.0
                small_height = 27.0
                menu_to_main_gap = 12.0
                main_button_height = 32.0
                small_y = button_top - small_height
                button_top = small_y - menu_to_main_gap - main_button_height

            button_height = 32.0
            button_gap = 9.0
            status_y = button_top - 3.0 * (button_height + button_gap) - 10.0
            content_bottom = status_y - 45.0

            # 底部保留 20 px 可见边距
            return max(0.0, 20.0 - content_bottom)

        def _clamp_panel_scroll(self) -> None:
            max_scroll = self._panel_max_scroll()
            self.scroll_target = min(max(self.scroll_target, 0.0), max_scroll)
            self.scroll_offset = min(max(self.scroll_offset, 0.0), max_scroll)

        def update_scroll_animation(self, dt: float) -> None:
            """将实际滚动位置平滑逼近目标位置

            使用指数型插值，不引入 Qt 动画或额外线程，仅在仍有位移时请求重绘
            """
            self._clamp_panel_scroll()
            difference = self.scroll_target - self.scroll_offset
            if abs(difference) <= 0.05:
                if self.scroll_offset != self.scroll_target:
                    self.scroll_offset = self.scroll_target
                    window.invalid = True
                return
            blend = min(1.0, max(0.0, dt) * 18.0)
            self.scroll_offset += difference * blend
            window.invalid = True

        def _draw_panel(self) -> None:
            self._clamp_panel_scroll()
            self._setup_2d()
            self.used_label_keys.clear()

            panel_x = self.view_width()
            panel_width = window.width - panel_x
            self._rect(
                panel_x, 0, panel_width, window.height, (0.075, 0.085, 0.10, 1.0)
            )
            self._rect(panel_x, 0, 1, window.height, (0.28, 0.31, 0.36, 1.0))

            # 左侧三维视图上的坐标系名称和 RGB 轴图例
            self._draw_world_annotations()
            self.slider_geometry.clear()
            self.button_geometry.clear()

            margin = 18.0
            content_x = panel_x + margin
            content_right = window.width - margin
            top = window.height - 25.0 + self.scroll_offset
            convention_name = (
                "传统 DH" if model.convention == "standard" else "Craig MDH"
            )

            self._label(
                "title", f"{config.robot_name} · {convention_name}", content_x, top, 14
            )
            top -= 25
            self._label(
                "renderer", self.opengl_info, content_x, top, 8, (155, 164, 176, 255)
            )
            top -= 28

            position = self.tcp[:3, 3]
            rpy = matrix_to_rpy_zyx(self.tcp[:3, :3])
            self._label(
                "tcp_xyz",
                f"TCP  x={position[0]:.4f}  y={position[1]:.4f}  z={position[2]:.4f} m",
                content_x,
                top,
                10,
            )
            top -= 20
            self._label(
                "tcp_rpy",
                "RPY  "
                f"{math.degrees(rpy[0]):.1f}°  "
                f"{math.degrees(rpy[1]):.1f}°  "
                f"{math.degrees(rpy[2]):.1f}°",
                content_x,
                top,
                10,
            )
            top -= 30

            row_height = 58.0
            slider_left = content_x
            slider_right = content_right
            for index, entry in enumerate(model.entries):
                row_y = top - index * row_height
                if row_y < -30 or row_y > window.height + 30:
                    continue
                selected = index == self.selected_joint
                if selected:
                    self._rect(
                        panel_x + 8,
                        row_y - 39,
                        panel_width - 16,
                        52,
                        (0.13, 0.17, 0.22, 0.95),
                    )
                unit = "°" if entry.joint_type in REVOLUTE_TYPES else "m"
                value = self._display_value(index)
                lower_display, upper_display = self._display_bounds(index)
                self._label(
                    f"joint_name_{index}",
                    f"{index + 1}. {entry.joint_name}",
                    content_x,
                    row_y,
                    10,
                    (240, 242, 245, 255) if selected else (205, 211, 218, 255),
                )
                self._label(
                    f"joint_value_{index}",
                    f"{value:.3f} {unit}",
                    content_right,
                    row_y,
                    10,
                    (255, 208, 90, 255) if selected else (210, 216, 224, 255),
                    "right",
                )

                slider_y = row_y - 24
                self._rect(
                    slider_left,
                    slider_y - 3,
                    slider_right - slider_left,
                    6,
                    (0.25, 0.28, 0.33, 1.0),
                )
                ratio = (value - lower_display) / max(
                    upper_display - lower_display, EPS
                )
                ratio = min(1.0, max(0.0, ratio))
                knob_x = slider_left + ratio * (slider_right - slider_left)
                self._rect(
                    slider_left,
                    slider_y - 3,
                    knob_x - slider_left,
                    6,
                    (0.12, 0.56, 0.92, 1.0),
                )
                self._rect(knob_x - 5, slider_y - 8, 10, 16, (0.95, 0.95, 0.97, 1.0))
                self.slider_geometry.append(
                    SliderGeometry(
                        index=index,
                        x0=slider_left,
                        x1=slider_right,
                        y=slider_y,
                        knob_x=knob_x,
                        lower_display=lower_display,
                        upper_display=upper_display,
                    )
                )

            button_top = top - len(model.entries) * row_height - 8

            # 可展开的坐标系选择菜单，每个坐标系都能独立开关
            if self.frame_menu_open:
                self._label(
                    "frame_menu_title",
                    "坐标系显示选择",
                    content_x,
                    button_top,
                    10,
                    (232, 236, 242, 255),
                )
                button_top -= 27.0
                item_height = 27.0
                for item_index, (frame_key, frame_name) in enumerate(
                    self._frame_items()
                ):
                    row_y = button_top - item_index * item_height
                    if -30 < row_y < window.height + 30:
                        checked = self.frame_visibility.get(frame_key, False)
                        box_x = content_x + 2.0
                        box_y = row_y - 7.0
                        self._rect(box_x, box_y, 14.0, 14.0, (0.30, 0.34, 0.40, 1.0))
                        if checked:
                            self._rect(
                                box_x + 3.0,
                                box_y + 3.0,
                                8.0,
                                8.0,
                                (0.12, 0.62, 0.96, 1.0),
                            )
                        self._label(
                            f"frame_option_{frame_key}",
                            frame_name,
                            box_x + 23.0,
                            row_y,
                            9,
                            (225, 230, 236, 255) if checked else (145, 153, 164, 255),
                        )
                        self.button_geometry.append(
                            ButtonGeometry(
                                f"frame_toggle:{frame_key}",
                                content_x,
                                row_y - 13.0,
                                panel_width - 2 * margin,
                                25.0,
                            )
                        )
                button_top -= len(self._frame_items()) * item_height + 4.0

                # “全部显示 / 全部隐藏”是坐标系菜单自身的操作行
                # 菜单按钮和下方主操作区分别预留高度，避免按钮重叠
                small_gap = 8.0
                small_height = 27.0
                menu_to_main_gap = 12.0
                main_button_height = 32.0
                small_width = (panel_width - 2 * margin - small_gap) * 0.5
                small_y = button_top - small_height
                for item_index, (name, label_text) in enumerate(
                    (("frames_all", "全部显示"), ("frames_none", "全部隐藏"))
                ):
                    bx = content_x + item_index * (small_width + small_gap)
                    self._rect(
                        bx,
                        small_y,
                        small_width,
                        small_height,
                        (0.13, 0.16, 0.20, 1.0),
                    )
                    self._label(
                        f"button_{name}",
                        label_text,
                        bx + small_width * 0.5,
                        small_y + small_height * 0.5,
                        9,
                        anchor_x="center",
                    )
                    self.button_geometry.append(
                        ButtonGeometry(name, bx, small_y, small_width, small_height)
                    )

                # 主操作按钮的第一行位于坐标系菜单按钮行的下方，保留明确间距
                # button_top 表示主按钮第一行的底边坐标
                button_top = small_y - menu_to_main_gap - main_button_height

            buttons = [
                ("zero", "全部回零"),
                ("mid", "限位中点"),
                ("camera", "复位视角"),
                (
                    "frames_menu",
                    "关闭坐标系菜单" if self.frame_menu_open else "选择坐标系",
                ),
                ("shot", "截图"),
                ("exit", "退出"),
            ]
            gap = 10.0
            button_width = (panel_width - 2 * margin - gap) * 0.5
            button_height = 32.0
            for index, (name, label_text) in enumerate(buttons):
                row, column = divmod(index, 2)
                bx = content_x + column * (button_width + gap)
                by = button_top - row * (button_height + 9)
                if -40 < by < window.height + 20:
                    self._rect(
                        bx, by, button_width, button_height, (0.16, 0.18, 0.22, 1.0)
                    )
                    self._label(
                        f"button_{name}",
                        label_text,
                        bx + button_width * 0.5,
                        by + button_height * 0.5,
                        10,
                        anchor_x="center",
                    )
                self.button_geometry.append(
                    ButtonGeometry(name, bx, by, button_width, button_height)
                )

            status_y = button_top - 3 * (button_height + 9) - 10
            self._label(
                "status", self.status, content_x, status_y, 9, (150, 190, 220, 255)
            )
            self._label(
                "help",
                "X红 · Y绿 · Z蓝 | 坐标系菜单可逐项开关 | C 全选/全不选",
                content_x,
                status_y - 22,
                8,
                (145, 153, 164, 255),
            )

            # 滚动范围由 _panel_max_scroll() 使用未滚动布局独立计算
            # 这里不再根据带 scroll_offset 的坐标反推，避免自反馈抖动

        def _slider_at(self, x: float, y: float) -> Optional[SliderGeometry]:
            for geometry in self.slider_geometry:
                if (
                    geometry.x0 - 8 <= x <= geometry.x1 + 8
                    and geometry.y - 15 <= y <= geometry.y + 15
                ):
                    return geometry
            return None

        def _button_at(self, x: float, y: float) -> Optional[ButtonGeometry]:
            for geometry in self.button_geometry:
                if (
                    geometry.x <= x <= geometry.x + geometry.width
                    and geometry.y <= y <= geometry.y + geometry.height
                ):
                    return geometry
            return None

        def _update_slider_from_x(self, geometry: SliderGeometry, x: float) -> None:
            ratio = (x - geometry.x0) / max(geometry.x1 - geometry.x0, EPS)
            ratio = min(1.0, max(0.0, ratio))
            display_value = geometry.lower_display + ratio * (
                geometry.upper_display - geometry.lower_display
            )
            self._set_joint_from_display(geometry.index, display_value)
            self.status = f"正在调整 {model.entries[geometry.index].joint_name}"

        def _handle_button(self, name: str) -> None:
            if name == "zero":
                self._zero_all()
            elif name == "mid":
                self._mid_all()
            elif name == "camera":
                self._reset_camera()
            elif name == "frames_menu":
                self.frame_menu_open = not self.frame_menu_open
                self._clamp_panel_scroll()
                self.status = (
                    "已展开坐标系选择菜单"
                    if self.frame_menu_open
                    else "已关闭坐标系选择菜单"
                )
                window.invalid = True
            elif name == "frames_all":
                self._set_all_frames_visible(True)
            elif name == "frames_none":
                self._set_all_frames_visible(False)
            elif name.startswith("frame_toggle:"):
                frame_key = name.split(":", 1)[1]
                new_state = not self.frame_visibility.get(frame_key, False)
                self.frame_visibility[frame_key] = new_state
                frame_name = dict(self._frame_items()).get(frame_key, frame_key)
                self.status = f"{frame_name} 坐标系已{'显示' if new_state else '隐藏'}"
                window.invalid = True
            elif name == "shot":
                self._save_screenshot()
            elif name == "exit":
                window.close()

        def draw(self) -> None:
            gl.glClearColor(0.035, 0.04, 0.05, 1.0)
            gl.glClear(gl.GL_COLOR_BUFFER_BIT | gl.GL_DEPTH_BUFFER_BIT)
            self._draw_world()
            self._draw_panel()

        def mouse_press(self, x: int, y: int, button: int) -> None:
            if x < self.view_width():
                if button == mouse.LEFT:
                    self.dragging_camera = True
                    self.last_mouse = (x, y)
                return
            if button != mouse.LEFT:
                return
            slider = self._slider_at(x, y)
            if slider is not None:
                self.active_slider = slider.index
                self._update_slider_from_x(slider, x)
                return
            button_geometry = self._button_at(x, y)
            if button_geometry is not None:
                self._handle_button(button_geometry.name)

        def mouse_release(self, button: int) -> None:
            if button == mouse.LEFT:
                self.dragging_camera = False
                self.active_slider = None

        def mouse_drag(self, x: int, y: int, dx: int, dy: int) -> None:
            if self.dragging_camera and x < self.view_width():
                self.camera_yaw -= dx * 0.008
                # Pyglet 的 dy 在鼠标向上移动时为正
                # 轨道相机使用相反符号，保证“向上拖动 -> 视角向上抬”更符合直觉
                self.camera_pitch = min(
                    math.radians(88.0),
                    max(math.radians(-88.0), self.camera_pitch - dy * 0.008),
                )
                window.invalid = True
                return
            if self.active_slider is not None:
                for geometry in self.slider_geometry:
                    if geometry.index == self.active_slider:
                        self._update_slider_from_x(geometry, x)
                        break

        def mouse_scroll(self, x: int, scroll_y: int) -> None:
            if x < self.view_width():
                factor = math.exp(-scroll_y * 0.12)
                self.camera_distance = min(
                    self.model_span * 30.0,
                    max(self.model_span * 0.25, self.camera_distance * factor),
                )
            else:
                # Pyglet: 向上滚 scroll_y > 0，向下滚 scroll_y < 0
                # 菜单采用常见语义：向下滚查看更下方内容，因此使用负号
                max_scroll = self._panel_max_scroll()
                self.scroll_target = min(
                    max(self.scroll_target - float(scroll_y) * 34.0, 0.0),
                    max_scroll,
                )
            window.invalid = True

        def key_press(self, symbol: int, modifiers: int) -> None:
            if symbol == key.ESCAPE:
                window.close()
                return
            if symbol == key.UP:
                self.selected_joint = (self.selected_joint - 1) % len(model.entries)
                window.invalid = True
                return
            if symbol == key.DOWN:
                self.selected_joint = (self.selected_joint + 1) % len(model.entries)
                window.invalid = True
                return
            if symbol in {key.LEFT, key.RIGHT}:
                entry = model.entries[self.selected_joint]
                lower, upper = joint_bounds(entry)
                span = upper - lower
                step = span * (0.002 if modifiers & key.MOD_SHIFT else 0.01)
                if entry.joint_type in REVOLUTE_TYPES:
                    step = max(
                        step, math.radians(0.05 if modifiers & key.MOD_SHIFT else 0.5)
                    )
                direction = -1.0 if symbol == key.LEFT else 1.0
                self._set_joint(
                    self.selected_joint,
                    self.q_values[self.selected_joint] + direction * step,
                )
                self.status = f"已调整 {entry.joint_name}"
                return
            if symbol == key.HOME:
                self._zero_all()
            elif symbol == key.M:
                self._mid_all()
            elif symbol == key.C:
                self._toggle_all_frames()
            elif symbol == key.R:
                self._reset_camera()
            elif symbol == key.S:
                self._save_screenshot()

    viewer = Viewer()
    pyglet.clock.schedule_interval(viewer.update_scroll_animation, 1.0 / 60.0)

    @window.event
    def on_draw() -> None:
        viewer.draw()

    @window.event
    def on_mouse_press(x: int, y: int, button: int, modifiers: int) -> None:
        viewer.mouse_press(x, y, button)

    @window.event
    def on_mouse_release(x: int, y: int, button: int, modifiers: int) -> None:
        viewer.mouse_release(button)

    @window.event
    def on_mouse_drag(
        x: int, y: int, dx: int, dy: int, buttons: int, modifiers: int
    ) -> None:
        viewer.mouse_drag(x, y, dx, dy)

    @window.event
    def on_mouse_scroll(x: int, y: int, scroll_x: int, scroll_y: int) -> None:
        viewer.mouse_scroll(x, scroll_y)

    @window.event
    def on_key_press(symbol: int, modifiers: int) -> None:
        viewer.key_press(symbol, modifiers)

    @window.event
    def on_resize(width_value: int, height_value: int) -> None:
        viewer.scroll_offset = 0.0
        viewer.scroll_target = 0.0
        window.invalid = True

    print("已打开轻量级 OpenGL 可视化窗口")
    print("OpenGL:", viewer.opengl_info)
    print("提示：若 Renderer 显示 llvmpipe/softpipe，则系统正在使用 CPU 软件渲染")
    pyglet.app.run()


# ========================= CLI =========================


def self_test() -> None:
    model = DhModel(
        convention="standard",
        entries=[
            DhEntry("joint1", "revolute", a=0.3, q_min=-math.pi, q_max=math.pi),
            DhEntry("joint2", "revolute", a=0.2, q_min=-math.pi, q_max=math.pi),
        ],
        model_base_transform=identity4(),
        model_tool_transform=identity4(),
    )
    config = VisualizerConfig(models={"standard": model})
    frames, tcp = forward_kinematics(config, model, [0.0, 0.0])
    assert len(frames) == 3
    assert np.allclose(tcp[:3, 3], [0.5, 0.0, 0.0], atol=1e-12)
    _, tcp_bent = forward_kinematics(config, model, [math.pi / 2.0, 0.0])
    assert np.allclose(tcp_bent[:3, 3], [0.0, 0.5, 0.0], atol=1e-12)
    print("自检通过：传统 DH FK 与二维二连杆预期一致")


def print_model_summary(config: VisualizerConfig, model: DhModel) -> None:
    name = "传统 DH" if model.convention == "standard" else "Craig 改进 DH"
    print("\n" + "=" * 72)
    print("即将可视化的模型")
    print("=" * 72)
    print(f"机器人: {config.robot_name}")
    print(f"参数来源: {config.source_description}")
    print(f"模型: {name}")
    print(f"DOF: {len(model.entries)}")
    print(f"模型来源字段: {model.source}")


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="DH/MDH 机械臂可视化工具")
    parser.add_argument("--report", type=Path, help="加载 v3/v3.1 TXT 报告")
    parser.add_argument(
        "--model",
        choices=["standard", "modified"],
        help="指定传统 DH 或 Craig MDH",
    )
    parser.add_argument("--manual", action="store_true", help="终端手动输入参数")
    parser.add_argument("--self-test", action="store_true", help="执行无界面 FK 自检")
    parser.add_argument("--width", type=int, default=1280, help="初始窗口宽度")
    parser.add_argument("--height", type=int, default=800, help="初始窗口高度")
    parser.add_argument("--no-vsync", action="store_true", help="关闭垂直同步")
    return parser.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = parse_args(argv)
    if args.self_test:
        self_test()
        return 0

    try:
        if args.report is not None:
            config = parse_report(args.report.expanduser().resolve())
        elif args.manual:
            config = manual_config()
        else:
            print("\n" + "=" * 72)
            print("轻量级 DH / MDH OpenGL 可视化工具")
            print("=" * 72)
            mode = prompt_choice(
                "参数来源",
                [
                    "读取 urdf_model_tool.py 导出的 TXT 报告",
                    "在终端手动输入 DH/MDH 参数",
                    "退出",
                ],
                0,
            )
            if mode == 0:
                config = parse_report(choose_report())
            elif mode == 1:
                config = manual_config()
            else:
                return 0

        model = select_model(config, args.model)
        print_model_summary(config, model)
        run_opengl_viewer(
            config,
            model,
            width=max(800, args.width),
            height=max(560, args.height),
            no_vsync=args.no_vsync,
        )
        return 0
    except (VisualizerError, OSError, ValueError) as exc:
        print(f"错误: {exc}", file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print("\n操作已取消")
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
