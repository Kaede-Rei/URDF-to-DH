"""Create, verify and reopen a portable kinematics bundle without loading executable code"""

from __future__ import annotations

import hashlib
import json
import math
import os
import tempfile
import zipfile
import zlib
from dataclasses import asdict, replace
from pathlib import Path

import numpy as np

if __package__:
    from . import urdf_model_tool as core
else:
    import urdf_model_tool as core

ToolError = core.ToolError
SEED = 20260726
FORMAT = 4
SAMPLE_COUNT = 1000
DOUBLE_LIMITS = {"position_m": 1e-7, "rotation_rad": 1e-7}
CONVENTIONS = ("standard", "modified", "native")
DH_FIELDS = ("theta", "d", "a", "alpha", "q_offset", "dh_sign")
MEMBERS = {"model.json", "validation.json", "arm_model.h", "arm_model.c"}


def _finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def _float32(value):
    if not _finite(value) or abs(value) > float(np.finfo(np.float32).max):
        raise ToolError("参数超出 float32 有限范围")
    return float(np.float32(value))


def _mapped_endpoints(row):
    return [row.actuator_zero + row.direction * row.reduction * (q - row.joint_zero)
            for q in (row.joint_min, row.joint_max)]


def transmission_errors(session: core.Session) -> list[str]:
    """Check one independently calibrated motor per active joint"""
    joints, rows = session.active_joints, session.transmission
    if not joints or len(rows) != len(joints):
        return ["执行器映射必须完整覆盖全部主动关节"]
    errors = []
    slots, ids, indices = set(), set(), set()
    for row in rows:
        idx, slot, motor = row.joint_index, row.actuator_slot, row.actuator_id
        if (type(idx) is not int or not 0 <= idx < len(joints)
                or idx in indices or row.joint_name != joints[idx].name):
            errors.append(f"{row.joint_name} 的关节名与索引不匹配或重复")
            continue
        indices.add(idx)
        joint = joints[idx]
        name = joint.name
        if type(slot) is not int or not 0 <= slot < len(joints) or slot in slots:
            errors.append(f"{name} 槽位必须唯一且在 0 到 {len(joints)-1} 之间")
        else:
            slots.add(slot)
        if type(motor) is not int or not 0 <= motor <= 0xffffffff or motor in ids:
            errors.append(f"{name} 执行器 ID 必须为唯一的无符号 32 位整数")
        else:
            ids.add(motor)
        unit = getattr(row, "actuator_unit", "rad")
        if unit != "rad" and not (unit == "m" and joint.joint_type == "prismatic"):
            errors.append(f"{name} 执行器单位不适用")
        if joint.joint_type == "continuous" and getattr(row, "wrap", "") != "unwrapped":
            errors.append(f"{name} 连续关节须采用累计多圈位置 unwrapped")
        values = (row.direction, row.reduction, row.joint_zero, row.actuator_zero,
                  row.joint_min, row.joint_max, row.actuator_min, row.actuator_max)
        if not all(_finite(v) for v in values):
            errors.append(f"{name} 方向、传动比、两端零位和限位必须是有限数")
            continue
        if row.direction not in (-1, 1) or row.reduction <= 0:
            errors.append(f"{name} 方向须为 ±1 且传动比须为正")
        if row.joint_min >= row.joint_max or row.actuator_min >= row.actuator_max:
            errors.append(f"{name} 上限须高于下限")
        if ((joint.limit.lower is not None and row.joint_min < joint.limit.lower)
                or (joint.limit.upper is not None and row.joint_max > joint.limit.upper)):
            errors.append(f"{name} 工作区间超出 URDF 限位")
        a, b = _mapped_endpoints(row)
        if min(a, b) < row.actuator_min or max(a, b) > row.actuator_max:
            errors.append(f"{name} 映射后的工作区间超出执行器限位")
        try:
            _, ratio, _, _, ql, qu, al, au, left, right = map(_float32, (*values, a, b))
            if not ratio or ql >= qu or al >= au or left == right:
                errors.append(f"{name} 映射在单精度下丢失可用范围")
        except ToolError as exc:
            errors.append(f"{name} {exc}")
    return errors


def _select(session, convention):
    if convention not in CONVENTIONS:
        raise ToolError("不支持的模型约定")
    if convention == "native":
        return core.generate_native_model(session)
    if convention in session.dh_models:
        return session.dh_models[convention]
    standard = session.dh_models.get("standard") or core.generate_standard_dh(session)
    return standard if convention == "standard" else core.convert_standard_to_modified(standard)


def _geometry(session, model):
    core.check_model_geometry(session, model)
    base = (core.as_rigid_transform(session.external_base_transform)
            @ core.as_rigid_transform(model.model_base_transform))
    tool = (core.as_rigid_transform(model.model_tool_transform)
            @ core.as_rigid_transform(session.external_tool_transform))
    entries = []
    for entry, joint in zip(model.entries, session.active_joints):
        row = asdict(entry)
        row.update(q_min=joint.limit.lower, q_max=joint.limit.upper)
        entries.append(row)
    return {"base": base.tolist(), "tool": tool.tolist(), "entries": entries}


def _quantize(value):
    if isinstance(value, dict):
        return {k: _quantize(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_quantize(v) for v in value]
    if value is None or isinstance(value, str):
        return value
    return _float32(value)


def _batch_fk(geometry, convention, q):
    """Replay the exported equations for a batch in the input scalar precision"""
    dtype = q.dtype
    t = np.asarray(geometry["base"], dtype=dtype)
    for i, row in enumerate(geometry["entries"]):
        move = row["joint_type"] == "prismatic"
        a = np.repeat(np.eye(4, dtype=dtype)[None], len(q), axis=0)
        if convention == "native":
            t = t @ np.asarray(row["origin"], dtype=dtype)
            x, y, z = axis = np.asarray(row["axis"], dtype=dtype)
            if move:
                a[:, :3, 3] = q[:, i, None] * axis
            else:
                cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]], dtype=dtype)
                c, s = np.cos(q[:, i, None, None]), np.sin(q[:, i, None, None])
                a[:, :3, :3] = c * a[:, :3, :3] + (1-c) * np.outer(axis, axis) + s * cross
        else:
            theta, d, length, alpha, offset, sign = (
                dtype.type(row[key]) for key in DH_FIELDS
            )
            if move:
                d = d + offset + sign * q[:, i]
            else:
                theta = theta + offset + sign * q[:, i]
            c, s, ca, sa = np.cos(theta), np.sin(theta), np.cos(alpha), np.sin(alpha)
            if convention == "standard":
                rows = ((c, -s*ca, s*sa, length*c), (s, c*ca, -c*sa, length*s), (0, sa, ca, d))
            else:
                rows = ((c, -s, 0, length), (s*ca, c*ca, -sa, -d*sa), (s*sa, c*sa, ca, d*ca))
            for r, columns in enumerate(rows):
                for col, value in enumerate(columns):
                    a[:, r, col] = value
        t = t @ a
    result = t @ np.asarray(geometry["tool"], dtype=dtype)
    if not np.isfinite(result).all():
        raise ToolError("模型计算超出可表示范围")
    return result.astype(float)


def _errors(q, reference, candidate, limits):
    position = np.linalg.norm(reference[:, :3, 3] - candidate[:, :3, 3], axis=1)
    rotation = np.array([core.rotation_error_rad(a, b) for a, b in zip(reference, candidate)])
    if not np.isfinite(position).all() or not np.isfinite(rotation).all():
        raise ToolError("计算误差包含非有限数")
    pi, ri = int(position.argmax()), int(rotation.argmax())
    passed = None if limits is None else bool(
        position[pi] <= limits["position_m"] and rotation[ri] <= limits["rotation_rad"]
    )
    return {
        "sample_count": len(q), "seed": SEED,
        "max_position_error_m": float(position[pi]), "max_rotation_error_rad": float(rotation[ri]),
        "max_position_q": q[pi].tolist(), "max_rotation_q": q[ri].tolist(),
        "passed": passed,
    }


def _joint_samples(session, transmission):
    joints = session.active_joints
    # Sample the calibrated multi-turn domain instead of a single turn
    if transmission:
        for i, joint in enumerate(joints):
            if joint.joint_type == "continuous":
                bounds = replace(joint.limit, lower=transmission[i]["joint_min"],
                                 upper=transmission[i]["joint_max"])
                joints[i] = replace(joint, joint_type="revolute", limit=bounds)
    return np.asarray(core.validation_samples(joints, SAMPLE_COUNT, SEED), dtype=float)


def _validate(session, manifest):
    convention = manifest["convention"]
    q = _joint_samples(session, manifest["transmission"])
    q32 = q.astype(np.float32)
    ref = np.asarray([core.reference_fk(session, v) for v in q])
    ref32 = np.asarray([core.reference_fk(session, v) for v in q32.astype(float)])
    candidate = _batch_fk(manifest["geometry"], convention, q)
    simulated = _batch_fk(manifest["geometry_f32"], convention, q32)
    double = _errors(q, ref, candidate, DOUBLE_LIMITS)
    if not double["passed"]:
        raise ToolError("导出的模型未通过双精度 FK 复算")
    single = _errors(q, ref, simulated, manifest["budget"])
    examples = []
    indices = [0, *range(SAMPLE_COUNT, len(q))]
    for result in (double, single):
        for key in ("max_position_q", "max_rotation_q"):
            indices.append(int(np.flatnonzero(np.all(q == result[key], axis=1))[0]))
    for i in dict.fromkeys(indices):
        examples.append({"q": q[i].tolist(), "expected": ref[i, :3].tolist()})
    return {
        "double": double, "double_tolerance": DOUBLE_LIMITS.copy(), "float32": single,
        "float32_same_input": _errors(q, ref32, simulated, None),
        "input_rounding": _errors(q, ref, ref32, None),
        "samples": examples, "method": "NumPy float32 simulation", "on_device": False,
    }


def preview_bundle(
    session: core.Session, convention: str, *, confirmed: bool = False, budget: dict | None = None,
) -> dict:
    """Compute a fresh export preview without touching the destination"""
    source = core.ensure_model(session)
    revision = session.revision
    core.ensure_chain(session)
    core.ensure_source_unchanged(source)
    if session.chain != core.find_joint_chain(source, session.base_link, session.tcp_link):
        raise ToolError("当前关节链与所选基座和末端不一致，请重新选链")
    if not session.active_joints:
        raise ToolError("当前链没有独立主动关节")
    if type(confirmed) is not bool:
        raise ToolError("需要显式确认映射")
    if budget is not None:
        if (not isinstance(budget, dict) or set(budget) != {"position_m", "rotation_rad"}
                or not all(_finite(v) and v >= 0 for v in budget.values())):
            raise ToolError("请提供非负且有限的位置与姿态预算")
    rows = []
    if confirmed:
        errors = transmission_errors(session)
        if errors:
            raise ToolError("，".join(errors))
        rows = [asdict(r) for r in sorted(session.transmission, key=lambda r: r.joint_index)]
    model = _select(session, convention)
    if model.convention != convention:
        raise ToolError("模型约定与导出选项不一致")
    geom = _geometry(session, model)
    manifest = {
        "format_version": FORMAT, "robot_name": source.robot_name,
        "source_sha256": source.source_sha256, "base_link": session.base_link,
        "tcp_link": session.tcp_link, "convention": convention,
        "precision": "float32", "length_unit": "m", "angle_unit": "rad",
        "layout": "row-major 3x4 [R | t]", "dof": len(session.active_joints),
        "joint_names": [j.name for j in session.active_joints],
        "joint_limits": [asdict(j.limit) for j in session.active_joints],
        "geometry": geom, "geometry_f32": _quantize(geom),
        "external_base_transform": session.external_base_transform,
        "external_tool_transform": session.external_tool_transform,
        "model_base_transform": model.model_base_transform,
        "model_tool_transform": model.model_tool_transform,
        "transmission": rows, "confirmed": confirmed, "budget": budget,
    }
    result = {"manifest": manifest, "validation": _validate(session, manifest)}
    core.ensure_source_unchanged(source)
    if session.revision != revision:
        raise ToolError("校验期间会话已修改，请重试")
    return result


def _template(name, **values):
    text = Path(__file__).with_name(name + ".in").read_text(encoding="utf-8")
    for key, value in values.items():
        text = text.replace(f"@{key}@", str(value))
    return text


def _literal(value):
    return _float32(value).hex() + "f"


def _array(values):
    return "{" + ", ".join(_literal(x) for x in values) + "}"


def _initializer(matrix):
    return "{{" + ", ".join(_array(row) for row in matrix[:3]) + "}}"


def _mapping_code(rows):
    if not rows:
        return ""
    declarations = []
    for row in rows:
        entry = core.TransmissionEntry(**row)
        values = (entry.direction * entry.reduction, entry.joint_zero, entry.actuator_zero,
                  entry.joint_min, entry.joint_max, entry.actuator_min, entry.actuator_max,
                  *_mapped_endpoints(entry))
        declarations.append("    {" + str(int(entry.actuator_slot)) + ", "
                            + ", ".join(_literal(x) for x in values) + "}")
    slots = sorted(rows, key=lambda r: r["actuator_slot"])
    ids = ", ".join(f'{int(r["actuator_id"])}u' for r in slots)
    return _template("arm_transmission.c", IDS=ids, ROWS=",\n".join(declarations))


def _c_files(manifest):
    convention = manifest["convention"]
    native = convention == "native"
    table = manifest["geometry_f32"]
    rows = []
    for row in table["entries"]:
        values = [
            str(int(row["joint_type"] == "prismatic")),
            _literal(row["q_min"]) if row["q_min"] is not None else "-FLT_MAX",
            _literal(row["q_max"]) if row["q_max"] is not None else "FLT_MAX",
        ]
        if native:
            values.extend([_initializer(row["origin"]), _array(row["axis"])])
        else:
            values.extend(_literal(row[field]) for field in DH_FIELDS)
        rows.append("    {" + ", ".join(values) + "}")
    header = _template("arm_model.h", DOF=len(rows), MAPPED=int(manifest["confirmed"]))
    source = _template(
        "arm_model.c", NATIVE=int(native), CRAIG=int(convention == "modified"),
        BASE=_initializer(table["base"]), TOOL=_initializer(table["tool"]),
        CHAIN=",\n".join(rows), TRANSMISSION=_mapping_code(manifest["transmission"]),
    )
    return {"arm_model.h": header.encode(), "arm_model.c": source.encode()}


def _json(value):
    return json.dumps(value, ensure_ascii=False, sort_keys=True, indent=2,
                      allow_nan=False).encode("utf-8")


def _sha(data):
    return hashlib.sha256(data).hexdigest()


def _reject_constant(value):
    raise ToolError(f"模型包包含非法数值 {value}")


def _read_members(path):
    # Never extract or execute archive members
    with zipfile.ZipFile(path) as archive:
        if len(archive.infolist()) != len(MEMBERS) or set(archive.namelist()) != MEMBERS:
            raise ToolError("模型包成员缺失、重复或未知")
        if sum(info.file_size for info in archive.infolist()) > 32 * 1024 * 1024:
            raise ToolError("模型包解压后超过 32 MiB")
        return {name: archive.read(name) for name in MEMBERS}


def _verify_replay(manifest, validation):
    geometry = manifest["geometry"]
    dof = manifest["dof"]
    samples = validation["samples"]
    if (type(dof) is not int or dof < 1 or len(geometry["entries"]) != dof
            or manifest["joint_names"] != [e["joint_name"] for e in geometry["entries"]]
            or manifest["convention"] not in CONVENTIONS
            or manifest["confirmed"] is not bool(manifest["transmission"])
            or manifest["geometry_f32"] != _quantize(geometry)
            or len(manifest["joint_limits"]) != dof
            or not samples or len(samples) > 2*dof + 9):
        raise ToolError("模型包的参数表、轴序或复验样本无效")
    q = np.asarray([v["q"] for v in samples], dtype=float)
    expected = np.asarray([v["expected"] for v in samples], dtype=float)
    if (q.shape != (len(samples), dof) or expected.shape != (len(samples), 3, 4)
            or not np.isfinite(q).all() or not np.isfinite(expected).all()):
        raise ToolError("复验输入或期望位姿无效")
    base = (core.as_rigid_transform(manifest["external_base_transform"])
            @ core.as_rigid_transform(manifest["model_base_transform"]))
    tool = (core.as_rigid_transform(manifest["model_tool_transform"])
            @ core.as_rigid_transform(manifest["external_tool_transform"]))
    for name, product in (("base", base), ("tool", tool)):
        if not np.allclose(core.as_rigid_transform(geometry[name]), product, rtol=1e-12, atol=1e-12):
            raise ToolError("模型包首尾补偿与几何表不一致")
    joints = []
    for row, limits in zip(geometry["entries"], manifest["joint_limits"]):
        joint = core.UrdfJoint(row["joint_name"], row["joint_type"], "", "",
                               limit=core.JointLimit(**limits))
        if (row["q_min"], row["q_max"]) != (joint.limit.lower, joint.limit.upper):
            raise ToolError("模型包关节限位与参数表不一致")
        joints.append(joint)
        if row["joint_type"] not in core.SUPPORTED_ACTIVE_JOINT_TYPES:
            raise ToolError("模型包含不支持的关节")
        if manifest["convention"] == "native":
            core.as_rigid_transform(row["origin"])
            if len(row["axis"]) != 3 or not math.isclose(np.linalg.norm(row["axis"]), 1):
                raise ToolError("模型包含非单位轴")
        elif row["dh_sign"] not in (-1, 1):
            raise ToolError("模型包含非法 DH 方向")
    if manifest["confirmed"]:
        mapping = [core.TransmissionEntry(**r) for r in manifest["transmission"]]
        errors = transmission_errors(core.Session(chain=joints, transmission=mapping))
        if errors:
            raise ToolError("，".join(errors))
    actual = _batch_fk(geometry, manifest["convention"], q)
    replay = _errors(q, expected, actual, DOUBLE_LIMITS)
    if not replay["passed"] or validation["double"]["passed"] is not True:
        raise ToolError("模型包样本与双精度复算结果不符")
    if manifest["budget"] is not None:
        simulated = _batch_fk(manifest["geometry_f32"], manifest["convention"], q.astype(np.float32))
        report = _errors(q, expected, simulated, manifest["budget"])
        if not report["passed"] or validation["float32"]["passed"] is not True:
            raise ToolError("模型包单精度误差超过预算")


def read_bundle(path: str | Path) -> dict:
    """Verify the stored checksums and sample FK without trusting archived C code"""
    try:
        files = _read_members(path)
        manifest = json.loads(files.pop("model.json"), parse_constant=_reject_constant)
        if manifest["format_version"] != FORMAT:
            raise ToolError("仅支持 v4 MCU 模型包")
        checksum = manifest.pop("manifest_sha256")
        if checksum != _sha(_json(manifest)):
            raise ToolError("模型清单摘要不匹配")
        manifest["manifest_sha256"] = checksum
        if manifest["sha256"] != {name: _sha(data) for name, data in files.items()}:
            raise ToolError("模型包文件摘要不匹配")
        validation = json.loads(files.pop("validation.json"), parse_constant=_reject_constant)
        _json(validation)
        _verify_replay(manifest, validation)
        if files != _c_files(manifest):
            raise ToolError("模型包的 C99 源码与本版生成器及参数表不一致")
        return {"manifest": manifest, "validation": validation}
    except ToolError:
        raise
    except (OSError, zipfile.BadZipFile, zlib.error, EOFError, ValueError, TypeError, LookupError,
            ArithmeticError, RuntimeError, AttributeError) as exc:
        raise ToolError(f"模型包损坏或格式无效，{exc}") from exc


def export_bundle(
    session: core.Session, convention: str, path: str | Path, *,
    confirmed: bool = False, budget: dict | None = None, overwrite: bool = False,
) -> dict:
    """Publish only a fully replayed bundle, preserving existing files on any failure"""
    target = Path(path)
    revision = session.revision
    if target.suffix.lower() != ".zip":
        raise ToolError("模型包文件名须以 .zip 结尾")
    if target.exists() and not overwrite:
        raise ToolError("目标文件已存在，请先确认覆盖")
    preview = preview_bundle(session, convention, confirmed=confirmed, budget=budget)
    manifest, validation = preview["manifest"], preview["validation"]
    if validation["float32"]["passed"] is False:
        raise ToolError("单精度仿真超过指定预算，请查看精度报告或更换模型约定")
    files = _c_files(manifest)
    files["validation.json"] = _json(validation)
    manifest["sha256"] = {name: _sha(data) for name, data in files.items()}
    manifest["manifest_sha256"] = _sha(_json(manifest))
    files["model.json"] = _json(manifest)

    temporary = None
    try:
        with tempfile.NamedTemporaryFile(dir=target.parent, delete=False) as stream:
            temporary = Path(stream.name)
            with zipfile.ZipFile(stream, "w", compression=zipfile.ZIP_DEFLATED) as archive:
                for name, content in files.items():
                    archive.writestr(name, content)
        reopened = read_bundle(temporary)
        if _json(reopened) != _json(preview):
            raise ToolError("写出的模型与当前配置不一致")
        core.ensure_source_unchanged(core.ensure_model(session))
        if session.revision != revision:
            raise ToolError("写入期间会话已修改，请重试")
        if overwrite:
            os.replace(temporary, target)
        else:
            os.link(temporary, target)
        return reopened
    except OSError as exc:
        raise ToolError(f"模型包写入失败，{exc}") from exc
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)
