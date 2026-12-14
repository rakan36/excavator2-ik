# Excavator: Bucket Inverse Kinematics

**Rakan Alatwan · ME 556 Robotic Concepts · Final Project (hardware)**

Closed-form inverse kinematics (IK) for the bucket of a scaled physical excavator. Given a target position for the bucket tooth and a fixed bucket angle, the solver calculates the boom and arm joint angles. The angles are saved to a trajectory file and run on the robot through ROS 2.

The target is in the vertical plane of the arm, measured from the **boom base pivot**: x forward and z up, in centimeters. Swing is not used.

**Demo video:** https://youtu.be/fvNnGtNDVf8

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
| `joint_constraints.png` | IK solution, rejected branch and joint limits for the demo target |
| `Excavator_IK_Report.pdf` / `.docx` | Write-up |

## How the joints are connected

I model the excavator as three links in one vertical plane: boom (26 cm), arm (13 cm) and bucket (9 cm, from the bucket pivot to the tooth). The controller reports a joint angle q for each joint. I convert these to link angles θ, measured from horizontal:

```
θ1 = 60° + q_boom
θ2 = θ1 − q_arm
θ3 = θ2 − 25° − 0.9387 · q_bucket

x = L1 cos θ1 + L2 cos θ2 + L3 cos θ3
z = L1 sin θ1 + L2 sin θ2 + L3 sin θ3
```

What this means:

- Each joint is measured relative to the link before it. When the boom moves, the arm and bucket move with it.
- The signs follow the controller. A larger boom reading raises the boom. A larger arm reading folds the arm in. A larger bucket reading curls the bucket in.
- The offsets (60°, 0°, −25°) are the link angles when a joint reads 0. I estimated them from side photos of the robot, so they are approximate.
- The 0.9387 factor comes from the bucket sensor recalibration (see below).

All of these values are in `excavator_geometry.json`.

## Joint limits

| Joint | Allowed range | Demo start | Demo IK solution |
|---|---|---|---|
| Boom | −60° to 5° | −20.5° | −10.03° |
| Arm | 52° to 112° | 94.0° | 65.94° |
| Bucket | 0° to 90° | 1.2° | 90° (chosen) |

The limits come from the excavator's controller config (`excavator2.yaml` in CIC-ConRobotics-2026). The solver in `excavator_ik.py` uses them in three places:

1. **Bucket goal.** If the bucket angle I ask for is outside 0–90°, the solver stops with an error (`inverse`).
2. **Candidate solutions.** Each IK solution is converted back to joint readings. Any reading outside its limits is dropped (`_equivalent_readings`). This also covers angles that differ by 360°.
3. **Forward kinematics.** Any joint angle outside the limits is refused (`check_angles`). A bad reading is never clamped into a pose that looks fine.

Every solution that is kept is also checked with forward kinematics. It must land on the target within 0.00001 mm.

For the demo target there are two IK branches. Only one fits inside the limits. The other one needs boom −68.9° and arm −146.6°, so the solver rejects it:

![IK solution kept by the solver and the joint limits](joint_constraints.png)

## How I set the bucket goal angle

The excavator has three joints, but the target has only two numbers (x and z). That means there are infinitely many joint combinations that reach the same point. To remove the extra freedom, I choose the bucket joint angle myself. The solver does not calculate it.

For the demo I chose **bucket = 90°**. This is full curl, the position that holds material in the bucket after a scoop. Any value from 0° to 90° can be used with `--bucket`.

With the bucket angle fixed, the arm and bucket act like one rigid link from the arm pivot to the tooth. For bucket = 90°:

- the bucket points β = −25° − 0.9387 × 90° = −109.5° from the arm line
- the combined arm + bucket link is 13.1 cm long and points 40.3° below the arm line

This leaves a two-link problem: the boom plus the combined link. I solve it in closed form with the law of cosines, then add the 40.3° back to get the real arm angle. That gives boom −10.03° and arm 65.94° for the demo target.

**Note:** 90° is the bucket joint angle, measured from the arm. It is not the bucket's angle to the ground. The bucket's angle to the ground (θ3) changes when the boom and arm move. At the demo pose θ3 = −125.5°, so the line from the bucket pivot to the tooth points down and back. To keep the bucket at the same angle to the ground while moving (for example, to carry material level), I would fix θ3 instead of the bucket joint. That is a possible next step.

### Bucket sensor recalibration

On the robot, the bucket stopped near 84° when I commanded 90°. The bucket physically reaches full curl before the old calibrated maximum. Its sensor reads about 23961 at full curl (median of repeated samples), so I changed `raw_at_max_angle` from 24200 to 23961. The minimum stays 20300. Now 90° means full curl.

The controller maps the raw range to 0–90°, so the same physical bucket position now reports a larger angle. The old range was 24200 − 20300 = 3900 counts. The new range is 23961 − 20300 = 3661 counts. So the model multiplies the bucket angle by 3661/3900 = 0.9387 to keep the same geometry. This config only works with raw minimum 20300 and maximum 23961.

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
