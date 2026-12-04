#!/usr/bin/env python3
"""Cross-check kinematics.fk() against the real robot description.

It rebuilds the forward kinematics straight from the <joint> origins and axes
in the URDF/xacro (no DH, no hand-derived formulas) and compares the result
with our DH-based fk() for many random joint angles.

Usage:  python3 tools/check_fk_vs_urdf.py path/to/arm.urdf.xacro
"""
import math
import os
import random
import sys
import xml.etree.ElementTree as ET

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from arm_control.kinematics import fk  # noqa: E402

CHAIN = ['joint1', 'joint2', 'joint3', 'joint4']
TOOL_LINK_LENGTH = 0.11      # tip = end of the end_effector box, along its z


def rot_axis(axis, angle):
    x, y, z = axis
    n = math.sqrt(x * x + y * y + z * z)
    x, y, z = x / n, y / n, z / n
    c, s, t = math.cos(angle), math.sin(angle), 1 - math.cos(angle)
    return [[t * x * x + c, t * x * y - s * z, t * x * z + s * y],
            [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c]]


def matvec(R, v):
    return [sum(R[i][k] * v[k] for k in range(3)) for i in range(3)]


def matmul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)]
            for i in range(3)]


def load_joints(path):
    joints = {}
    for j in ET.parse(path).getroot().iter('joint'):
        if j.find('parent') is None:        # skip <ros2_control><joint>
            continue
        origin = j.find('origin')
        joints[j.get('name')] = {
            'xyz': [float(v) for v in origin.get('xyz').split()],
            'axis': [float(v) for v in j.find('axis').get('xyz').split()]
            if j.find('axis') is not None else None,
            'lim': (float(j.find('limit').get('lower')),
                    float(j.find('limit').get('upper')))
            if j.find('limit') is not None else None,
        }
    return joints


def urdf_fk(joints, q):
    """Walk the chain: translate by the joint origin, rotate by the joint."""
    pos = [0.0, 0.0, 0.0]
    R = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    for name, qi in zip(CHAIN, q):
        j = joints[name]
        off = matvec(R, j['xyz'])
        pos = [p + o for p, o in zip(pos, off)]
        R = matmul(R, rot_axis(j['axis'], qi))
    off = matvec(R, [0.0, 0.0, TOOL_LINK_LENGTH])
    return [p + o for p, o in zip(pos, off)]


def main():
    path = sys.argv[1]
    joints = load_joints(path)
    random.seed(1)
    worst = 0.0
    for _ in range(2000):
        q = [random.uniform(*joints[n]['lim']) for n in CHAIN]
        a = urdf_fk(joints, q)
        b = fk(q)
        worst = max(worst, max(abs(u - v) for u, v in zip(a, b)))
    zero = urdf_fk(joints, [0, 0, 0, 0])
    print('URDF tip at q=0      :', [round(v, 4) for v in zero])
    print('our fk() at q=0      :', [round(v, 4) for v in fk([0, 0, 0, 0])])
    print(f'max |URDF - fk()| over 2000 random poses: {worst:.2e} m')
    print('PASS' if worst < 1e-9 else 'FAIL')
    sys.exit(0 if worst < 1e-9 else 1)


if __name__ == '__main__':
    main()
