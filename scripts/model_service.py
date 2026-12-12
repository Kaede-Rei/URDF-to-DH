"""URDF 工作台的本地模型会话，所有几何运算都使用米和弧度"""

from __future__ import annotations

import math
from dataclasses import asdict
from pathlib import Path

import numpy as np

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
            "frames": {name: frame.tolist() for name, frame in link_frames(model, {}).items()},
        }

    def check(self, revision):
        if revision != self.session.revision:
            raise u.ToolError("模型已切换，请使用当前版本重新操作")

    def select(self, base, tip):
        session = self.session
        u.select_chain(session, base, tip)
        self.models = {}
        return {
            "revision": session.revision,
            "base": session.base_link,
            "tip": session.tcp_link,
            "chain": [asdict(j) for j in session.chain],
            "initial": [initial_value(j) for j in session.active_joints],
            "mapping": [asdict(t) for t in u.default_transmission(session.active_joints)],
        }

    def pose(self, q):
        session = self.session
        u.ensure_chain(session)
        active = session.active_joints
        if len(active) != len(q) or not all(math.isfinite(x) for x in q):
            raise u.ToolError("请为每个主动轴提供一个有限关节量")
        values = dict(zip((j.name for j in active), q))
        frames = link_frames(session.model, values)
        return {
            "frames": {name: t.tolist() for name, t in frames.items()},
            "tcp": u.reference_fk(session, q).tolist(),
        }
