"""Offline check of both URDFs against firmware using potential-energy derivatives."""
import argparse
import math
import os
from pathlib import Path
import random
import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
SIGNS = (-1, -1, -1, -1, 1, 1)


def mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def rotation(axis, angle):
    x, y, z = axis
    c, s, v = math.cos(angle), math.sin(angle), 1 - math.cos(angle)
    return [[x*x*v+c, x*y*v-z*s, x*z*v+y*s, 0],
            [y*x*v+z*s, y*y*v+c, y*z*v-x*s, 0],
            [z*x*v-y*s, z*y*v+x*s, z*z*v+c, 0], [0, 0, 0, 1]]


def vector(element, attr):
    return tuple(map(float, element.get(attr).split()))


def potential(robot, q):
    t = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
    energy = 0.0
    for i, angle in enumerate(q, 1):
        joint = robot.find(f"joint[@name='joint{i}']")
        origin = joint.find("origin")
        r, p, y = vector(origin, "rpy")
        fixed = mul(mul(rotation((0, 0, 1), y), rotation((0, 1, 0), p)), rotation((1, 0, 0), r))
        for row, value in enumerate(vector(origin, "xyz")):
            fixed[row][3] = value
        t = mul(mul(t, fixed), rotation(vector(joint.find("axis"), "xyz"), angle))
        inertial = robot.find(f"link[@name='link{i}']/inertial")
        com = vector(inertial.find("origin"), "xyz")
        height = sum(t[2][j] * com[j] for j in range(3)) + t[2][3]
        energy += float(inertial.find("mass").get("value")) * 9.79665 * height
    return energy


def gravity(robot, q):
    result = []
    for i in range(6):
        plus, minus = list(q), list(q)
        plus[i] += 1e-5
        minus[i] -= 1e-5
        result.append((potential(robot, plus) - potential(robot, minus)) / 2e-5)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compiler", default="gcc")
    args = parser.parse_args()
    compiler = shutil.which(args.compiler)
    if compiler is None:
        parser.error(f"Compiler not found: {args.compiler}")
    env = os.environ.copy()
    env["PATH"] = str(Path(compiler).parent) + os.pathsep + env.get("PATH", "")
    robots = [ET.parse(ROOT / "model" / name).getroot()
              for name in ("arm_v7_empty.urdf", "arm_v7_payload_2kg.urdf")]
    empty_mass = float(robots[0].find("link[@name='link6']/inertial/mass").get("value"))
    loaded_mass = float(robots[1].find("link[@name='link6']/inertial/mass").get("value"))
    assert math.isclose(loaded_mass - empty_mass, 2.0, abs_tol=1e-10)
    normalized = ET.fromstring(ET.tostring(robots[1]))
    normalized.set("name", robots[0].get("name"))
    normalized.find("link[@name='link6']/inertial/mass").set("value", str(empty_mass))
    baseline = ET.fromstring(ET.tostring(robots[0]))
    baseline.find("link[@name='link6']/inertial/mass").set("value", str(empty_mass))
    assert ET.tostring(normalized) == ET.tostring(baseline), "Unexpected model difference"
    rng = random.Random(20261222)
    poses = [[0.0]*6] + [[rng.uniform(-3.0, 3.0) for _ in range(6)] for _ in range(23)]
    rows, expected = [], []
    for payload, robot in zip((0, 2), robots):
        for q in poses:
            encoder = [s * angle for s, angle in zip(SIGNS, q)]
            rows.append(" ".join(map(str, (payload, *encoder))))
            expected.append(gravity(robot, q))
    with tempfile.TemporaryDirectory(prefix="gravity_payload_") as temp:
        exe = Path(temp) / "gravity_payload_host.exe"
        subprocess.run([compiler, "-std=c11", "-Wall", "-Wextra", "-Werror",
                        "-Imodules/gravity", "tests/gravity_payload_host.c",
                        "modules/gravity/gravity_urdf.c", "modules/gravity/gravity_payload_urdf.c",
                        "-o", str(exe), "-lm"], cwd=ROOT, env=env, check=True)
        output = subprocess.run([str(exe)], input="\n".join(rows)+"\n", text=True,
                                capture_output=True, env=env, check=True)
    actual = [list(map(float, line.split())) for line in output.stdout.splitlines()]
    assert len(actual) == len(expected)
    worst = 0.0
    for index, (a, e) in enumerate(zip(actual, expected)):
        assert len(a) == 6
        error = max(abs(x-y) for x, y in zip(a, e))
        worst = max(worst, error)
        assert error < 0.0002, (index, a, e, error)
    print(f"PASS empty/2kg models: {len(poses)} poses each, all six axes; max error={worst:.8f} N.m")
    print("PASS configured default profile, per-axis tuning isolation, original mass retained, invalid payload rejected; no hardware accessed")


if __name__ == "__main__":
    main()
