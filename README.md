# MuJoCo Robot Arm — Vision-Guided Pick and Place

A work-in-progress simulated robot arm built from scratch in MuJoCo and Python.

The robot has a rotating waist, shoulder, elbow, wrist and two-finger gripper. An overhead camera estimates the cube's position, inverse kinematics calculates the joint angles, and PD-controlled joints pick the cube and place it on a target pad. After lifting, the controller checks whether the cube actually left the table and retries once if the grasp failed.

## Current result

**Harder test: 99/100 successful trials (99%)**, run on 1 January 2027.

In each trial, both the cube and the target pad were randomised:

- cube forward distance `x`: 0.28–0.52 m from the robot base centre
- cube sideways distance `y`: −0.28–0.28 m
- pad position: `x` 0.15–0.35 m, `y` 0.15–0.40 m (a safe zone fully on the table)

A trial counted as successful only when the cube finished **within 3 cm** of the pad centre and remained on the table surface.

Earlier baseline, 27 December 2026: **100/100** with a smaller cube area, the pad rotated from the cube position, and a 7 cm success rule. The January test is deliberately harder: wider cube area, independently randomised pad, stricter success rule. The remaining ~1% failure is grasp/carry slip, not camera error (camera error was typically 0.1–0.5 cm).

See [the evaluation note](notes/classic-brain-baseline.md) for details, the pad-placement bug found during testing, and limitations.

## What works now

- MuJoCo physics world with gravity, collisions and a table
- Hinge and slide joints
- PD motor control using `kp` stiffness and `kv` damping
- Two-finger gripper sequencing
- Inverse kinematics for reaching a cube
- Waist turning with `atan2(y, x)` and reach calculation with `hypot(x, y)`
- Overhead-camera cube detection from green pixels
- Camera-estimation error measured against the simulated cube position
- Grasp checking and one automatic retry after a failed lift
- Randomised trials with per-trial results saved to `results.csv`

## Run it

Install the dependencies:

```powershell
py -m pip install -r requirements.txt
```

Run the 100-trial classic-brain evaluation:

```powershell
py src/classic_brain_trials.py
```

The evaluation runs without opening the MuJoCo viewer. It prints the camera error, final pad distance and success/failure for every trial, then appends the results to `results.csv`.

The earlier fixed-position pick-and-place program is still available:

```powershell
py src/robot_arm_pick_place.py
```

## Progress

- [x] First MuJoCo physics world
- [x] Pendulum and hinge joint
- [x] PD-controlled motor joint
- [x] Multi-joint robot arm
- [x] Gripper
- [x] First pick-and-place
- [x] Inverse kinematics
- [x] Cube anywhere on the table
- [x] Camera finds the cube automatically
- [x] Grasp check and automatic retry
- [x] Randomised pick-and-place trials
- [x] Measured classic-brain success rate: **100/100**
- [x] Wider randomisation, randomised pad and stricter 3 cm success rule: **99/100**
- [ ] Reinforcement-learning controller comparison
- [ ] Classic-vs-RL evaluation under matched conditions

## Project direction

This project is being developed toward adaptive vision-guided robotic manipulation. The classic camera + inverse-kinematics + PD-control baseline is complete and has passed a harder randomised test. The next stages are failure-boundary testing under disturbances, then imitation learning, diffusion/flow matching and reinforcement learning compared against this baseline over matched randomised trials.

## Notes

- [Lessons 1–4 notebook](notes/lessons-1-4.md)
- [Classic-brain baseline](notes/classic-brain-baseline.md)

This is an active learning and research-preparation project, so the code and results will change as new capabilities are added.
