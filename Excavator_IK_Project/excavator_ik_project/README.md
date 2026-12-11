# Excavator: Bucket Inverse Kinematics

**Rakan Alatwan · ME 556 Robotic Concepts · Final Project (hardware)**

Closed-form inverse kinematics (IK) for the bucket of a scaled physical excavator. Given a target position for the bucket tooth and a fixed bucket angle, the solver calculates the boom and arm joint angles. The angles are saved to a trajectory file and run on the robot through ROS 2.

The target is in the vertical plane of the arm, measured from the **boom base pivot**: x forward and z up, in centimeters. Swing is not used.

**Demo video:** https://youtu.be/4B2Y_IbCrj8

## Result

Demo target: tooth at **x = 24 cm, z = 9 cm** with the bucket at 90°.

| | Boom | Arm | Bucket | Tooth x | Tooth z |
|---|---|---|---|---|---|
| **Target** (IK solution sent to the robot) | −10.03° | 65.94° | 90.00° | 24 cm | 9 cm |
| **Achieved** (joint sensors after settling; tooth measured with a ruler) | −8.69° | 69.25° | 89.84° | 25 cm | 9 cm |
| **Model prediction** (forward kinematics of the achieved joint angles) | — | — | — | 23.2 cm | 9.1 cm |

- **Tooth error, achieved vs. target: 1.0 cm** (one measured trial).
- **Model error, prediction vs. ruler: 1.8 cm.** At five other poses measured earlier, the model error was 0.61–1.63 cm (RMS 1.25 cm).

**What did not work:** the controller reports "Trajectory completed SUCCESSFULLY" before the arm settles. In the measured run the arm was still oscillating by about ±3° when success was reported, and it then settled 3.3° past its target. The boom settled about 1.3° above its target in every run.

## Connection to class

HW2 applied forward kinematics and Newton–Raphson IK to a simulated 7-DOF Panda arm with given geometry. This project extends that work to hardware:

1. **Physical robot.** Link lengths were measured on the excavator, joint-angle offsets were estimated from photos, and the model was checked against ruler measurements.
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
| `validation_measurements.csv` | Five measured poses vs. model predictions |
| `hardware_trials.json` | Log of every hardware run, including the measured demo |
| `position_error.png` | Model error at the five measured poses |
| `Excavator_IK_Report.pdf` / `.docx` | Write-up |

## Kinematic model

Lengths: boom L1 = 0.26 m, arm L2 = 0.13 m, bucket pivot to tooth L3 = 0.09 m. q is the joint angle the controller reports, and theta is the absolute angle of each link from horizontal (degrees):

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

On hardware the bucket stopped near 84° when commanded to 90°, because the bucket physically reaches full curl before the old calibrated maximum. Its sensor reads about 23961 at full curl (median of repeated samples), so I changed `raw_at_max_angle` from 24200 to 23961 (minimum stays 20300). Now 90° means full curl.

The controller maps the raw range to 0–90°, so the same physical bucket position now reports a larger angle. The old range was 24200 − 20300 = 3900 counts and the new one is 23961 − 20300 = 3661 counts, so the model multiplies the bucket angle by 3661/3900 = 0.9387 to keep the same geometry. Use this configuration only with raw minimum 20300 and maximum 23961.

## Usage

### Part 1: Check the solver (no robot needed)

These commands only need Python 3 and can run on any computer. Open a terminal in this folder.

**Run the automated tests.** This checks forward and inverse kinematics against each other at 300 random poses, plus joint limits and bad inputs.

```bash
python3 -m unittest -v test_kinematics.py
```

Expected: `Ran 8 tests ... OK`

**Solve IK for a target.** This only calculates; nothing is sent to the robot.

```bash
python3 excavator_ik.py ik --x-cm 24 --z-cm 9 --bucket 90
```

Expected: boom −10.03°, arm 65.94°, bucket 90°

**Forward kinematics.** Give joint angles and get the tooth position. This example uses the achieved angles from the demo.

```bash
python3 excavator_ik.py fk --boom -8.69 --arm 69.25 --bucket 89.84
```

Expected: x ≈ 23.2 cm, z ≈ 9.1 cm

**Make a trajectory file for a new target.** Example: x = 26 cm, z = 8 cm. It will not overwrite an existing file.

```bash
python3 plan_target.py --x-cm 26 --z-cm 8 --bucket 90 --output target_26_8.yaml
```

Expected: writes `target_26_8.yaml` with boom −14.48°, arm 58.79°, bucket 90°. If a target has more than one valid IK solution, the script lists them and asks you to choose one with `--branch`. Targets that are out of reach or outside the joint limits are rejected.

### Part 2: Run on the robot

This needs the lab ROS PC with ROS 2 Jazzy, the excavator server already running, the bucket empty, the area clear and the emergency stop within reach.

**Step 1. Set up the ROS environment** (once per terminal):

```bash
cd ~/ws_conrobotics/CIC-ConRobotics-2026
source /opt/ros/jazzy/setup.bash
source install/setup.bash
source network/setup_zenoh.sh client ros-pc ros-pc
```

Then go back to this folder.

**Step 2. Send the target to the excavator.** Use `demo_target.yaml`, or any file made with `plan_target.py`.

```bash
ros2 run excavator_control excavator_trajectory_client demo_target.yaml \
  --action-name /excavator2/upper_arm_controller/follow_joint_trajectory \
  --seconds-per-waypoint 10
```

The terminal prints desired vs. actual joint angles and ends with `Trajectory completed SUCCESSFULLY`.

**Step 3. Read where the arm actually stopped.** Wait until the arm stops moving, then run:

```bash
python3 read_bucket_position.py
```

It prints the average joint angles from 20 sensor samples and the model's estimate of the tooth x and z. It only reads; it sends no motion.

**Step 4. Measure the tooth with a ruler,** horizontally (x) and vertically (z) from the boom base pivot, and compare with the target.

The solver checks joint limits only. It does not plan a collision-free path or guarantee a straight tooth path. Do not run another motion client at the same time.

## Limitations and next steps

- Angle offsets are photo-based estimates; the accuracy check covers a small region of the workspace.
- Ruler measurements are to the nearest centimeter.
- The demo accuracy comes from one measured trial.
- Next steps: keep the arm holding its target after the goal completes, repeat measured trials, fit the offsets to the measurements, and test scooping with a loaded bucket.

## Robot software

The excavator's ROS 2 control stack is in [CICPSU/CIC-ConRobotics-2026](https://github.com/CICPSU/CIC-ConRobotics-2026), `robots/excavator/excavator_control`.
