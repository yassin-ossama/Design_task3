# arm_control

Kinematics (FK / IK) and the `/pick_and_place` action server for the 4-DOF arm (Lab 3).

| File | What it is |
|------|------------|
| `arm_control/kinematics.py` | DH table, `fk()`, `ik()`, `ik_all()`, singularity check (pure Python) |
| `arm_control/pick_and_place_server.py` | Action server + state machine (status 0 -> 1 -> 2 -> 3) |
| `test/test_kinematics.py` | Unit tests (no ROS needed) |
| `tools/check_fk_vs_urdf.py` | Cross-checks `fk()` against the joint origins/axes in the URDF |
| `KINEMATICS.md` | DH parameters and IK derivation (bonus write-up) |

Depends on: `arm_interfaces` (the `PickAndPlace.action`), `arm_simulation` (Gazebo, controllers).

## Dependencies
Same as Lab 2 (`ros-jazzy-ros-gz`, `ros-jazzy-gz-ros2-control`, `ros-jazzy-ros2-controllers`, `ros-jazzy-xacro`).
Nothing extra: `kinematics.py` uses only the Python standard library.

## Build
```bash
cd ~/ros2_ws        # the workspace that contains arm_interfaces, arm_simulation, arm_control
colcon build --symlink-install
source install/setup.bash
```
Build `arm_interfaces` first if colcon complains about the action type:
`colcon build --symlink-install --packages-select arm_interfaces && source install/setup.bash`

## Run (each terminal: `source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash`)

| Terminal | Command | Expected |
|----------|---------|----------|
| 1 | `ros2 launch arm_simulation sim.launch.py` | Gazebo + RViz2, both controllers `active` |
| 2 | `ros2 run arm_control pick_and_place_server` | `pick_and_place action server ready` |
| 3 | goal (below) | arm picks, carries, drops |

Optional 4th terminal for the real servos: `ros2 run arm_hardware hardware_bridge`
(or use `ros2 launch arm_simulation simulation_control.launch.py`, which starts Gazebo + the bridge).

```bash
ros2 action send_goal /pick_and_place arm_interfaces/action/PickAndPlace \
"{pick_pose: {position: {x: 0.1, y: 0.0, z: 0.2},
              orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}},
  drop_pose: {position: {x: 0.2, y: 0.1, z: 0.05},
              orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}" --feedback
```
You should see `status: 0` with `distance` falling to ~0, then `status: 1`, `status: 2`
(distance falling again), `status: 3`, and finally `success: true`.

Unreachable target (should be aborted immediately, arm does not move):
```bash
ros2 action send_goal /pick_and_place arm_interfaces/action/PickAndPlace \
"{pick_pose: {position: {x: 0.6, y: 0.0, z: 0.2}}, drop_pose: {position: {x: 0.2, y: 0.1, z: 0.05}}}"
```

## Parameters
`ros2 run arm_control pick_and_place_server --ros-args -p tolerance_mm:=15.0`

| Parameter | Default | Meaning |
|-----------|---------|---------|
| `tolerance_mm` | 10.0 | arrival tolerance (FK distance to target) |
| `move_time` | 3.0 s | time given to the controller for each move |
| `move_timeout` | 15.0 s | give up (abort) if the target is not reached |
| `gripper_open` / `gripper_closed` | 0.8 / 0.0 rad | `gripper_joint` values (see URDF) |
| `gripper_time`, `gripper_tolerance`, `gripper_timeout` | 1.0 s, 0.05 rad, 5 s | gripper phase |
| `feedback_rate` | 10 Hz | feedback / arrival-check frequency |
| `joint_state_timeout` | 5 s | wait for `/joint_states` before aborting |

## How it works
```
goal(pick, drop) -> IK(pick), IK(drop)   (unreachable -> abort, nothing moves)
status 0: publish trajectory (joint1..4 + gripper open) -> feedback until FK(/joint_states) is within tolerance
status 1: gripper -> closed, wait for /joint_states, feedback distance = 0
status 2: publish trajectory to drop pose (gripper closed) -> feedback until arrived
status 3: gripper -> open, wait, feedback distance = 0  -> result success = true
```
* Every trajectory contains all 5 joints (`joint1..joint4`, `gripper_joint`), so Gazebo and the serial
  bridge (which looks joints up by name) both understand it.
* One goal at a time: a second goal is rejected while one is running. A cancel holds the arm in place.
* The gripper opens while the arm approaches the pick pose.

## Tests
```bash
cd src/arm_control
python3 -m pytest -q test                                              # FK/IK unit tests
python3 tools/check_fk_vs_urdf.py ../arm_simulation/urdf/arm.urdf.xacro # FK vs the real URDF
```
