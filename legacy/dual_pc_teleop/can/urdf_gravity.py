"""Offline serial-arm kinematics and gravity; no hardware/native dependencies.

URDF angles are radians. gravity is acceleration in the base frame (m/s^2).
hold_torque = dU/dq = - external_gravity_torque, in URDF joint coordinates.
It is NOT a tested motor command or a safe output limit.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from configs.roles import FOLLOWER_CALIBRATION, FOLLOWER_URDF, FUTURE_SMALL_ARM_URDF

DEFAULT_URDF = FOLLOWER_URDF
DEFAULT_CALIBRATION = FOLLOWER_CALIBRATION
SMALL_ARM_MODEL_NAME = "Custom controller 2"
GRAVITY = (0.0, 0.0, -9.79665)


def validate_output_axes(axes):
    axes = tuple(axes)
    if not axes or any(type(i) is not int or not 0 <= i <= 5 for i in axes):
        raise ValueError("output joints must be J0..J5; J6 gripper is excluded")
    if len(set(axes)) != len(axes):
        raise ValueError("duplicate output joints")
    return axes


def parse_output_joints(names):
    names = [str(name).upper() for name in names] or ["J5"]
    if any(name not in {f"J{i}" for i in range(6)} for name in names):
        raise ValueError("output joints must be j0..j5 (case-insensitive); J6 gripper is excluded")
    return validate_output_axes(int(name[1]) for name in names)


def vector(values, size=3):
    result = [float(v) for v in values]
    if len(result) != size or not all(math.isfinite(v) for v in result):
        raise ValueError(f"expected {size} finite numbers")
    return result


def dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def cross(a, b):
    return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]


def identity():
    return [[float(i == j) for j in range(4)] for i in range(4)]


def multiply(a, b):
    return [[sum(a[i][k]*b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def transform(t, point, direction=False):
    return [sum(t[i][j]*point[j] for j in range(3)) + (0 if direction else t[i][3])
            for i in range(3)]


def rotation(axis, angle):
    x, y, z = axis
    c, s, v = math.cos(angle), math.sin(angle), 1-math.cos(angle)
    t = identity()
    t[:3] = [[x*x*v+c, x*y*v-z*s, x*z*v+y*s, 0],
             [y*x*v+z*s, y*y*v+c, y*z*v-x*s, 0],
             [z*x*v-y*s, z*y*v+x*s, z*z*v+c, 0]]
    return t


def origin(element):
    if element is None:
        return identity()
    xyz = vector(element.get("xyz", "0 0 0").split())
    roll, pitch, yaw = vector(element.get("rpy", "0 0 0").split())
    t = multiply(multiply(rotation([0, 0, 1], yaw), rotation([0, 1, 0], pitch)),
                 rotation([1, 0, 0], roll))
    for i in range(3):
        t[i][3] = xyz[i]
    return t


def load_calibration(path=DEFAULT_CALIBRATION):
    data = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    if data.get("angle_unit") != "rad" or data.get("joint_order") != [f"J{i}" for i in range(6)]:
        raise ValueError("calibration requires J0..J5 in radians")
    if data.get("model_joint_order") != [f"joint{i}" for i in range(1, 7)]:
        raise ValueError("calibration URDF joint order differs")
    data["encoder_zero_rad"] = vector(data["encoder_zero_rad"], 6)
    data["position_sign"] = vector(data["position_sign"], 6)
    if any(v not in (-1, 1) for v in data["position_sign"]):
        raise ValueError("position signs must be +/-1")
    if vector(data.get("angle_scale", []), 6) != [1]*6:
        raise ValueError("this calibration expects unit angle scale")
    records = data.get("joints", [])
    if len(records) != 6:
        raise ValueError("calibration requires six joint records")
    for i, record in enumerate(records):
        if (record.get("joint") != f"J{i}" or record.get("urdf_joint") != f"joint{i+1}" or
                record.get("encoder_zero_rad") != data["encoder_zero_rad"][i] or
                record.get("position_sign") != data["position_sign"][i]):
            raise ValueError(f"J{i}: inconsistent calibration record")
    return data


def encoder_to_q(encoder, calibration):
    return [sign*(e-zero) for e, zero, sign in zip(vector(encoder, 6),
            calibration["encoder_zero_rad"], calibration["position_sign"])]


class ArmModel:
    """Strict six-joint serial URDF reader; never silently drops a link or mass."""

    def __init__(self, path=DEFAULT_URDF):
        self.path = Path(path).resolve()
        root = ET.parse(self.path).getroot()
        self.name = root.get("name")
        links, joints = root.findall("link"), root.findall("joint")
        if len(links) != 7 or len({l.get('name') for l in links}) != 7:
            raise ValueError("expected seven uniquely named links")
        if len(joints) != 6 or {j.get('name') for j in joints} != {f"joint{i}" for i in range(1, 7)}:
            raise ValueError("expected exactly six unique joints joint1..joint6")
        self.links, self.joints = [], []
        by_name = {link.get("name"): link for link in links}
        previous = "base_link"
        if previous not in by_name:
            raise ValueError("base_link missing")
        chain = [previous]
        for i in range(1, 7):
            joint = next(j for j in joints if j.get("name") == f"joint{i}")
            if joint.get("type") not in ("revolute", "continuous"):
                raise ValueError("only revolute/continuous joints are supported")
            if joint.find("parent").get("link") != previous:
                raise ValueError("URDF joint order is not a serial base_link chain")
            child = joint.find("child").get("link")
            if child not in by_name or child in chain:
                raise ValueError("invalid/repeated child link")
            axis_element = joint.find("axis")
            axis = vector((axis_element.get("xyz") if axis_element is not None else "1 0 0").split())
            norm = math.sqrt(dot(axis, axis))
            if norm < 1e-12:
                raise ValueError("zero joint axis")
            limit = joint.find("limit")
            bounds = None if limit is None else vector([limit.get("lower"), limit.get("upper")], 2)
            if bounds and bounds[0] > bounds[1]:
                raise ValueError("invalid joint limits")
            self.joints.append(dict(name=f"joint{i}", axis=[v/norm for v in axis],
                                    origin=origin(joint.find("origin")), bounds=bounds))
            chain.append(child)
            previous = child
        for name in chain:
            link = by_name[name]
            inertial = link.find("inertial")
            if inertial is None or inertial.find("mass") is None:
                raise ValueError(f"missing mass/COM: {name}")
            mass = float(inertial.find("mass").get("value"))
            if not math.isfinite(mass) or mass < 0:
                raise ValueError("invalid mass")
            com = transform(origin(inertial.find("origin")), [0, 0, 0])
            visual = link.find("visual")
            mesh = visual.find("geometry/mesh") if visual is not None else None
            mesh_path, scale, color = None, [1.0]*3, [0.7, 0.7, 0.7, 1]
            if mesh is not None:
                filename = mesh.get("filename", "")
                if filename.startswith("package://"):
                    # The small-arm URDF was exported with its ROS package name
                    # ("Custom controller 2"). Resolve package-relative assets
                    # from the model package root, independent of that name.
                    package_path = filename[len("package://"):].split("/", 1)
                    if len(package_path) != 2 or not package_path[1]:
                        raise ValueError(f"invalid package mesh URI: {filename}")
                    mesh_path = self.path.parent.parent / package_path[1]
                elif "://" in filename:
                    raise ValueError(f"unsupported mesh URI: {filename}")
                else:
                    mesh_path = self.path.parent / filename
                mesh_path = mesh_path.resolve()
                if not mesh_path.is_file():
                    raise ValueError(f"missing mesh: {mesh_path}")
                scale = vector(mesh.get("scale", "1 1 1").split())
                rgba = visual.find("material/color")
                if rgba is not None:
                    color = vector(rgba.get("rgba").split(), 4)
            self.links.append(dict(name=name, mass=mass, com=com, mesh=mesh_path,
                scale=scale, color=color, visual=origin(visual.find("origin") if visual is not None else None)))
        self.moving_mass = sum(link["mass"] for link in self.links[1:])
        self.total_mass = sum(link["mass"] for link in self.links)

    def forward(self, q):
        q = vector(q, 6)
        transforms, pivots, axes = [identity()], [], []
        for joint, angle in zip(self.joints, q):
            at_joint = multiply(transforms[-1], joint["origin"])
            pivots.append(transform(at_joint, [0, 0, 0]))
            axes.append(transform(at_joint, joint["axis"], direction=True))
            transforms.append(multiply(at_joint, rotation(joint["axis"], angle)))
        coms = [transform(t, link["com"]) for t, link in zip(transforms, self.links)]
        return dict(transforms=transforms, pivots=pivots, axes=axes, coms=coms)

    def potential(self, q, gravity=GRAVITY):
        g = vector(gravity)
        return -sum(link["mass"]*dot(g, com) for link, com in zip(self.links, self.forward(q)["coms"]))

    def evaluate(self, q, gravity=GRAVITY):
        g, q = vector(gravity), vector(q, 6)
        pose = self.forward(q)
        hold = []
        for i, (axis, pivot) in enumerate(zip(pose["axes"], pose["pivots"])):
            external = 0.0
            for link, com in zip(self.links[i+1:], pose["coms"][i+1:]):
                r = [c-p for c, p in zip(com, pivot)]
                force = [link["mass"]*v for v in g]
                external += dot(axis, cross(r, force))
            hold.append(-external)
        # Always compute all six torques; output selection is applied afterwards.
        return dict(q=q, hold_torque=hold, potential_j=-sum(link["mass"]*dot(g, com)
                    for link, com in zip(self.links, pose["coms"])), **pose)

    def public_pose(self, q, axes=(5,)):
        axes = validate_output_axes(axes)
        result = self.evaluate(q)
        q = result["q"]
        warnings = [f"J{i}: outside CAD limit (not a verified hardware limit)"
                    for i, (angle, joint) in enumerate(zip(q, self.joints))
                    if joint["bounds"] and not joint["bounds"][0] <= angle <= joint["bounds"][1]]
        return dict(q_rad=result["q"], q_deg=[math.degrees(v) for v in result["q"]],
                    **{f"j{i}_hold_nm": result["hold_torque"][i] for i in axes},
                    potential_j=result["potential_j"],
                    transforms=result["transforms"], pivots=result["pivots"],
                    coms=result["coms"], limit_warnings=warnings)


def validate_model(model, axes=(5,)):
    """Compare all six analytic holding torques with an independent energy gradient."""
    axes = validate_output_axes(axes)
    scenarios = [("zero", [0]*6), ("shoulder", [0, 0.3, 0, 0, 0, 0]),
                 ("elbow", [0, 0, 0.6, 0, 0, 0]),
                 ("wrist", [0, 0, 0, 0, 0.5, 0]),
                 ("roll_90", [0, 0, 0, 0, 0, math.pi/2]),
                 ("mixed", [0.2, -0.2, 0.5, 0.3, -0.4, 0.8])]
    rows, epsilon, max_error = [], 1e-6, 0.0
    for name, q in scenarios:
        result = model.evaluate(q)
        error = 0.0
        for i in range(6):
            plus, minus = q.copy(), q.copy()
            plus[i] += epsilon
            minus[i] -= epsilon
            derivative = (model.potential(plus)-model.potential(minus))/(2*epsilon)
            error = max(error, abs(derivative-result["hold_torque"][i]))
        max_error = max(max_error, error)
        rows.append(dict(name=name, q_rad=q,
                         **{f"j{i}_hold_nm": result["hold_torque"][i] for i in axes},
                         potential_j=result["potential_j"], all_axes_energy_error_nm=error))
    if max_error > 1e-6:
        raise ValueError(f"gravity/energy gradient disagreement: {max_error}")
    return dict(passed=True, model=model.path.name, output_joints=[f"J{i}" for i in axes], gravity_base_m_s2=list(GRAVITY),
                moving_mass_kg=model.moving_mass, total_mass_kg=model.total_mass,
                all_axes_max_energy_error_nm=max_error, scenarios=rows,
                physical_validation="pending: base +Z vertical, pose alignment, CAD masses/COMs",
                motor_torque_direction="not tested; model torque is not a motor command")
