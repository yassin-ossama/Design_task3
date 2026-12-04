# Kinematics of the arm: DH parameters, FK and IK

## 1. The robot
Dimensions from the URDF (`arm_simulation/urdf/arm.urdf.xacro`) and the Lab 3 PDF (metres).

| Joint | Axis | Connects | Offset to next joint |
|-------|------|----------|----------------------|
| joint1 | Z (yaw) | base -> L1 | 0.071 above the ground |
| joint2 | Y (pitch) | L1 -> L2 | 0.10 above joint1 (L1) |
| joint3 | Y (pitch) | L2 -> L3 | 0.128 along L2 |
| joint4 | Y (pitch) | L3 -> gripper body | 0.07 along L3 |
| tool tip | | | 0.11 along the gripper body |

All joints are limited to +-1.5708 rad (+-90 deg). The shoulder (joint2) is at height 0.071 + 0.10 = **0.171 m**.
With all joints at 0 the arm points straight up: tip at (0, 0, 0.479).

Joint1 turns the whole arm about the vertical axis; joints 2, 3, 4 are parallel, so after joint1 the arm
is a **planar 3-link arm** in a vertical plane. That is what makes a closed-form IK possible.

## 2. DH parameters (modified / Craig convention, as in the PDF)
`T(i-1 -> i) = Rot_x(alpha_{i-1}) Trans_x(a_{i-1}) Rot_z(theta_i) Trans_z(d_i)`

| i | alpha_{i-1} | a_{i-1} (m) | d_i (m) | theta_i | Notes |
|---|-------------|-------------|---------|---------|-------|
| 1 | 0 | 0 | 0.171 | q1 | frame 1 sits at the shoulder (joint1 axis meets joint2 axis there) |
| 2 | -90 deg | 0 | 0 | q2 - 90 deg | alpha = -90 turns z2 onto the Y axis; the -90 deg offset makes x2 point along L2 at q2 = 0 |
| 3 | 0 | 0.128 | 0 | q3 | |
| 4 | 0 | 0.07 | 0 | q4 | |
| E | 0 | 0.11 | 0 | 0 | fixed: tool tip |

## 3. Forward kinematics
`T_total = T01 T12 T23 T34 T4E`; the last column of `T_total` is the tip position (x, y, z).
Multiplying it out gives the closed form (phi = q2 + q3 + q4 is the gripper pitch from the vertical):

```
r = L2 sin(q2) + L3 sin(q2+q3) + Lg sin(phi)
z = 0.171 + L2 cos(q2) + L3 cos(q2+q3) + Lg cos(phi)
x = r cos(q1),   y = r sin(q1)
```
(L2 = 0.128, L3 = 0.07, Lg = 0.11). Both forms agree to 1e-16 m.

## 4. Inverse kinematics (analytical)
Input: tip (x, y, z). Three pitch joints for a 2D target (r, z) leave one free parameter, so the gripper
pitch **phi** is chosen (default: try phi = 180 deg = pointing straight down, then nearby angles).

1. **Heading:** `q1 = atan2(y, x)`; `r = sqrt(x^2 + y^2)`. (Second option: q1 + 180 deg with r negative,
   i.e. the arm leans backwards.) `zc = z - 0.171`.
2. **Wrist point** (position of joint4): remove the gripper
   `pr = r - Lg sin(phi)`, `pz = zc - Lg cos(phi)`.
3. **Two-link problem (L2, L3)** with the law of cosines:
   `cos(q3) = (pr^2 + pz^2 - L2^2 - L3^2) / (2 L2 L3)`.
   If |cos(q3)| > 1 the wrist point is out of reach -> **unreachable**.
   `q3 = +-acos(...)` gives the two elbow configurations.
4. **Shoulder:** `q2 = atan2(pr, pz) - atan2(L3 sin(q3), L2 + L3 cos(q3))`.
5. **Wrist:** `q4 = phi - q2 - q3`.
6. **Limits:** keep only solutions with all |q| <= 1.5708. If none -> unreachable (the action is aborted
   with `success = False` before the arm moves).

When several solutions remain, the one closest to the current joint angles is used (smooth motion).

**Singularities handled/detected:** `cos(q3) = +-1` (arm fully stretched or folded: one degree of freedom
is lost) and a target on the base axis (r = 0: q1 is undefined, the previous heading is kept).
`kinematics.is_singular(q)` reports both and the server logs a warning.

## 5. Verification
| Check | Result |
|-------|--------|
| `fk([0,0,0,0])` equals the URDF home pose | (0, 0, 0.479) |
| `fk()` vs a FK rebuilt from the URDF joint origins/axes, 2000 random poses | max error 1.7e-16 m |
| `IK(FK(q))` returns q (given phi), 5000 random poses | always among the returned solutions |
| `FK(IK(p))` equals p | error < 1e-9 m |
| Targets beyond the reach / below the floor | `ik()` returns `None` |

PDF sample poses (gripper pitch chosen automatically):

| Pose | (x, y, z) m | q1..q4 (deg) | phi |
|------|-------------|--------------|-----|
| pick | (0.10, 0.00, 0.20) | 0.0, 5.2, 76.7, 88.1 | 170 deg |
| drop | (0.20, 0.10, 0.05) | 26.6, 87.9, 18.3, 58.8 | 165 deg |

Reproduce with `python3 -m pytest -q test` and `python3 tools/check_fk_vs_urdf.py <arm.urdf.xacro>`.
