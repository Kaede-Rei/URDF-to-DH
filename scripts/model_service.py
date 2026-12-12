"""URDF 工作台的本地模型会话，所有几何运算都使用米和弧度"""

from __future__ import annotations

import math
from copy import deepcopy
from dataclasses import asdict
from pathlib import Path

import numpy as np

if __package__:
    from . import mcu_export, urdf_model_tool as u
else:
    import mcu_export
    import urdf_model_tool as u


def initial_value(joint):
    low, high = joint.limit.lower, joint.limit.upper
    if (low is None or low <= 0) and (high is None or high >= 0):
        return 0.0
    if low is not None and high is not None:
        return low / 2 + high / 2
    return low if low is not None else high


def link_frames(model, values):
    """未选分支使用合法初始位，从动轴沿自身局部轴运动"""
    frames = {u.root_links(model)[0]: np.eye(4)}
    children = {}
    by_name = {j.name: j for j in model.joints}
    for joint in model.joints:
        children.setdefault(joint.parent, []).append(joint)

    def value(joint):
        if joint.name not in values:
            if joint.mimic and not joint.mimic_error:
                m = joint.mimic
                values[joint.name] = value(by_name[m["joint"]]) * m["multiplier"] + m["offset"]
            else:
                values[joint.name] = initial_value(joint)
        return values[joint.name]

    queue = list(frames)
    while queue:
        parent = queue.pop()
        for joint in children.get(parent, []):
            if joint.joint_type in u.SUPPORTED_ACTIVE_JOINT_TYPES:
                relative = u.urdf_fk([joint], [value(joint)])
            else:
                relative = u.rpy_xyz_transform(joint.origin_xyz, joint.origin_rpy)
            frames[joint.child] = frames[parent] @ relative
            queue.append(joint.child)
    return frames


class ModelService:
    def __init__(self):
        self.session = u.Session()
        self.models = {}

    def open(self, path):
        model = u.parse_urdf(Path(path))
        frames = link_frames(model, {})
        if not all(np.isfinite(frame).all() for frame in frames.values()):
            raise u.ToolError("关节位姿超出数值范围")
        self.session = u.Session(model=model, revision=self.session.revision + 1)
        self.models = {}
        return {
            "revision": self.session.revision,
            "file": model.path.name,
            "robot": model.robot_name,
            "sha": model.source_sha256,
            "links": model.links,
            "roots": u.root_links(model),
            "leaves": u.leaf_links(model),
            "joints": [asdict(j) for j in model.joints],
            "geometry": model.geometry,
            "frames": {name: frame.tolist() for name, frame in frames.items()},
        }

    def check(self, revision):
        if revision != self.session.revision:
            raise u.ToolError("模型已切换，请使用当前版本重新操作")

    def select(self, base, tip):
        # 先在新会话上完成建链，失败不破坏目前的选择
        session = u.Session(model=self.session.model, revision=self.session.revision)
        if not any(j.joint_type in u.SUPPORTED_ACTIVE_JOINT_TYPES
                   for j in u.find_joint_chain(u.ensure_model(session), base, tip)):
            raise u.ToolError("链中只有固定关节，请选取包含主动轴的末端")
        u.select_chain(session, base, tip)
        bounds = u.sampling_bounds(session.active_joints)
        models = {"native": u.generate_native_model(session)}
        diagnostic = ""
        try:
            standard = u.generate_standard_dh(session)
            models["standard"] = standard
            models["modified"] = u.convert_standard_to_modified(standard)
        except (u.ToolError, np.linalg.LinAlgError, ArithmeticError, ValueError) as exc:
            diagnostic = f"DH 建系失败，请检查相邻轴或改用原生链，{exc}"
        session.dh_models = {k: v for k, v in models.items() if k != "native"}
        self.models = models
        self.session = session
        return {
            "revision": session.revision,
            "models": {key: asdict(value) for key, value in self.models.items()},
            "diagnostic": diagnostic,
            "bounds": list(zip(*bounds)),
            "base": session.base_link,
            "tip": session.tcp_link,
            "chain": [asdict(j) for j in session.chain],
            "initial": [initial_value(j) for j in session.active_joints],
            "mapping": [asdict(t) for t in u.default_transmission(session.active_joints)],
        }

    def snapshot(self):
        # 模型快照与交互会话隔离，避免后台验证改写新链
        u.ensure_chain(self.session)
        return deepcopy(self)

    def validate(self, convention, cancelled=lambda: False):
        model = self.models[convention]
        u.ensure_source_unchanged(self.session.model)
        result = u.validate_fk_model(self.session, model, cancelled=cancelled)
        u.ensure_source_unchanged(self.session.model)
        return asdict(result)

    def pose(self, q, convention="standard"):
        session = self.session
        u.ensure_chain(session)
        active = session.active_joints
        if len(active) != len(q) or not all(math.isfinite(x) for x in q):
            raise u.ToolError("请为每个主动轴提供一个有限关节量")
        values = dict(zip((j.name for j in active), q))
        frames = link_frames(session.model, values)
        model = self.models[convention]
        ref, actual = u.reference_fk(session, q), u.model_fk(session, model, q)
        dh_frames = []
        if convention != "native":
            transform = frames[session.base_link] @ np.asarray(model.model_base_transform)
            dh_frames.append(transform.tolist())
            step = u.standard_dh_transform if convention == "standard" else u.modified_dh_transform
            for entry, angle in zip(model.entries, q):
                transform = transform @ step(entry, angle)
                dh_frames.append(transform.tolist())
        return {
            "frames": {name: t.tolist() for name, t in frames.items()},
            "tcp": ref.tolist(),
            "candidate": actual.tolist(),
            "dhFrames": dh_frames,
            "position": float(np.linalg.norm(ref[:3, 3] - actual[:3, 3])),
            "rotation": u.rotation_error_rad(ref, actual),
        }

    def bundle(self, data, destination=None):
        confirmed = data.get("confirmed") is True
        snapshot = self.snapshot()
        if confirmed:
            snapshot.session.transmission = [u.TransmissionEntry(**row) for row in data["mapping"]]
        options = dict(confirmed=confirmed, budget=data.get("budget"))
        if destination is not None:
            return mcu_export.export_bundle(snapshot.session, data["convention"], destination,
                                            overwrite=data.get("overwrite") is True, **options)
        return mcu_export.preview_bundle(snapshot.session, data["convention"], **options)

    def inspect(self, path):
        bundle = mcu_export.read_bundle(path)
        meta = bundle["manifest"]
        model = self.session.model
        bundle["sourceChecked"] = False
        if model and model.source_sha256 == meta["source_sha256"]:
            u.ensure_source_unchanged(model)
            session = u.Session(model=model)
            u.select_chain(session, meta["base_link"], meta["tcp_link"])
            if [j.name for j in session.active_joints] != meta["joint_names"]:
                raise u.ToolError("模型包轴序与源文件不一致")
            session.external_base_transform = meta["external_base_transform"]
            session.external_tool_transform = meta["external_tool_transform"]
            for sample in bundle["validation"]["samples"]:
                ref = u.reference_fk(session, sample["q"])
                expected = np.vstack([sample["expected"], [0, 0, 0, 1]])
                if (np.linalg.norm(ref[:3, 3] - expected[:3, 3]) > 1e-7
                        or u.rotation_error_rad(ref, expected) > 1e-7):
                    raise u.ToolError("模型包样本与当前 URDF 的计算结果不一致")
            bundle["sourceChecked"] = True
        return bundle


def serve():
    """在主线程串行切换会话，耗时的双精度验证只读取各自的快照"""
    import json
    import sys
    import threading

    service = ModelService()
    output_lock = threading.Lock()
    stop = threading.Event()

    def reply(request_id, result=None, error=None):
        message = {"id": request_id, "result": result, "error": error}
        line = json.dumps(message, ensure_ascii=False, allow_nan=False)
        with output_lock:
            print(line, flush=True)

    def verify(request_id, snapshot, convention, cancel):
        try:
            result = snapshot.validate(convention, cancel.is_set)
            reply(request_id, result)
        except Exception as exc:
            reply(request_id, error=str(exc))

    for line in sys.stdin:
        request_id = None
        try:
            message = json.loads(line)
            request_id = message["id"]
            action, data = message["action"], message["data"]
            if action in {"open", "select", "cancel", "validate"}:
                stop.set()
                stop = threading.Event()
            if action not in {"open", "inspect", "cancel"}:
                service.check(data["revision"])
            if action == "open":
                result = service.open(data["path"])
            elif action == "select":
                result = service.select(data["base"], data["tip"])
            elif action == "pose":
                result = service.pose(data["q"], data["convention"])
            elif action == "validate":
                threading.Thread(target=verify, daemon=True, args=(
                    request_id, service.snapshot(), data["convention"], stop)).start()
                continue
            elif action == "cancel":
                result = True
            elif action == "preview":
                result = service.bundle(data)
            elif action == "export":
                result = service.bundle(data, data["path"])
            elif action == "inspect":
                result = service.inspect(data["path"])
            else:
                raise u.ToolError("未识别的工作台操作")
            reply(request_id, result)
        except Exception as exc:
            reply(request_id, error=str(exc))
    stop.set()


if __name__ == "__main__":
    serve()
