# Excavator: Bucket Inverse Kinematics

**Rakan Alatwan · ME 556 Robotic Concepts · Final Project (hardware)**

Closed-form inverse kinematics that places the bucket tooth of a scaled physical excavator at a chosen point, then sends the joint targets to the robot through ROS 2.

Given a tooth target (x, z) and a fixed bucket joint angle, the solver returns the boom and arm joint angles. Swing is held fixed. Coordinates are measured from the **boom base pivot**: x forward, z up, in centimeters on the command line.

**Demo video:** https://youtu.be/4B2Y_IbCrj8

## Result

| | Boom | Arm | Bucket | Tooth x / z |
|---|---|---|---|---|
| Target | −10.03° | 65.94° | 90.0° | 24 / 9 cm |
| Settled feedback | −8.69° | 69.25° | 89.84° | — |
| Ruler measurement | | | | **25 / 9 cm** |

- **Tooth error from target: 1.0 cm** (single measured trial).
- Model estimate at the settled pose: 23.2 / 9.1 cm (1.8 cm from the measurement).
- Static model check at five measured poses: 0.61–1.63 cm error, RMS 1.25 cm.

**What did not work:** the controller reports "Trajectory completed SUCCESSFULLY" before the arm settles. In the measured run the arm was still oscillating by about ±3° at completion and then rested 3.3° past its target. The boom consistently stops about 1.3° short.

## Connection to class

HW2 applied forward kinematics and Newton–Raphson IK to a simulated 7-DOF Panda arm with given geometry. This project extends that work to hardware:

1. **Physical robot.** Link lengths and joint-angle offsets were measured on the excavator and checked against ruler measurements.
2. **Closed-form IK.** With the bucket angle fixed, the arm and bucket are combined into one effective link, which reduces the problem to two-link geometry. Both elbow branches are returned, joint limits are enforced and no initial guess is needed.
3. **ROS 2 execution.** Solutions are exported to the excavator's FollowJointTrajectory controller and run on the robot.
4. **Independent check.** The final tooth position is measured with a ruler rather than taken from the model.

## Files

| File | Purpose |
|---|---|
| `excavator_ik.py` | Forward and inverse kinematics; command-line `fk` and `ik` |
| `plan_target.py` | Solves IK for a target and writes a trajectory YAML |
| `demo_target.yaml` | IK target for x = 24 cm, z = 9 cm, bucket 90° |
| `read_bucket_position.py` | Reads `/excavator2/joint_states` and estimates the tooth position (read only) |
| `excavator_geometry.json` | Link lengths, offsets, signs, joint limits and bucket sensor scale |
| `test_kinematics.py` | 8 unit tests, including 300 FK/IK round trips |
| `validation_measurements.csv` | Five measured poses vs. model |
| `hardware_trials.json` | Hardware trial log |
| `position_error.png` | Model error at the five measured poses |
| `Excavator_IK_Report.pdf` | Write-up |

## Kinematic model

Lengths: boom L1 = 0.26 m, arm L2 = 0.13 m, bucket pivot to tooth L3 = 0.09 m. Angles in degrees:

```
theta1 = q_boom + 60
theta2 = theta1 - q_arm
theta3 = theta2 - (3661/3900) * q_bucket - 25

x = L1 cos(theta1) + L2 cos(theta2) + L3 cos(theta3)
z = L1 sin(theta1) + L2 sin(theta2) + L3 sin(theta3)
```

For a fixed bucket angle, the arm and bucket form the vector `L2 + L3·exp(i·beta)` with `beta = -25° - (3661/3900)·q_bucket`. Its length and direction turn the problem into standard planar two-link IK. Each solution is mapped back to controller angles, filtered by joint limits and verified with forward kinematics.

The angle offsets were estimated from side photos and are provisional. A bucket command of 90° is the calibrated full-curl joint position, not 90° relative to the ground.

### Bucket sensor recalibration

On hardware the bucket stopped near 84° when commanded to 90°. The raw sensor reading at full curl was about 23961 (median of repeated samples), so I changed the bucket's `raw_at_max_angle` from 24200 to 23961 (minimum stays 20300). To keep the geometry identical at the same raw reading, the model scales the bucket angle by 3661/3900 = 0.9387. Use this configuration only with raw minimum 20300 and maximum 23961.

## Usage

Tested with ROS 2 Jazzy on the lab ROS PC.

```bash
cd ~/ws_conrobotics/CIC-ConRobotics-2026
source /opt/ros/jazzy/setup.bash
source install/setup.bash
source network/setup_zenoh.sh client ros-pc ros-pc
```

Then, from this folder:

```bash
# Run the tests
python3 -m unittest -v test_kinematics.py

# Solve IK (calculation only)
python3 excavator_ik.py ik --x-cm 24 --z-cm 9 --bucket 90

# Forward kinematics from joint readings
python3 excavator_ik.py fk --boom -8.69 --arm 69.25 --bucket 89.84

# Write a trajectory file for a new target (will not overwrite existing files)
python3 plan_target.py --x-cm 24 --z-cm 9 --bucket 90 --output another_target.yaml
```

If a target has more than one IK branch, `plan_target.py` prints them and asks for `--branch`. Unreachable targets are rejected.

**Run on the robot** (excavator server already running, bucket empty, area clear, emergency stop within reach):

```bash
ros2 run excavator_control excavator_trajectory_client demo_target.yaml \
  --action-name /excavator2/upper_arm_controller/follow_joint_trajectory \
  --seconds-per-waypoint 10
```

**Read the achieved pose** after the arm has settled:

```bash
python3 read_bucket_position.py
```

The solver checks joint limits only. It does not plan a collision-free path or guarantee a straight tooth path. Do not run another motion client at the same time.

## Limitations and next steps

- Angle offsets are photo-based estimates; the accuracy check covers a small region of the workspace.
- Ruler measurements are to the nearest centimeter.
- The demo accuracy comes from one measured trial.
- Next steps: hold the arm after goal completion, repeat measured trials, fit the offsets from measurements, and test loaded scooping.

## Source integration

Robot control stack: [CICPSU/CIC-ConRobotics-2026](https://github.com/CICPSU/CIC-ConRobotics-2026), `robots/excavator/excavator_control`.
