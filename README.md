# MuJoCo Robot Arm — Pick and Place

A work-in-progress simulated robot arm built from scratch in MuJoCo and Python.

The current robot has a rotating waist, shoulder, elbow, wrist and two-finger gripper. It calculates the joint angles needed to reach a cube, picks the cube from different positions on a table, and places it on a target pad.

## What works now

- MuJoCo physics world with gravity, collisions and a table
- Hinge and slide joints
- PD motor control using `kp` stiffness and `kv` damping
- Code-based joint control with smooth target movement
- Two-finger gripper sequencing
- Inverse kinematics for reaching a cube
- Waist turning with `atan2(y, x)` so the cube can be placed on either side of the robot
- Reach calculation with `hypot(x, y)`
- Pick-and-place onto a target pad

## Run it

Install MuJoCo:

```powershell
py -m pip install mujoco
```

Run the current pick-and-place program:

```powershell
py src/robot_arm_pick_place.py
```

Change `CUBE_X` and `CUBE_Y` in the program to move the cube. These values are measured in metres from the centre of the robot base: `CUBE_X` is forward distance and `CUBE_Y` is sideways distance.

## Progress

- [x] First MuJoCo physics world
- [x] Pendulum and hinge joint
- [x] PD-controlled motor joint
- [x] Multi-joint robot arm
- [x] Gripper
- [x] First pick-and-place
- [x] Inverse kinematics
- [x] Cube anywhere on the table
- [ ] Camera finds the cube automatically
- [ ] Randomised pick-and-place trials
- [ ] Reinforcement-learning controller comparison
- [ ] Measured success-rate evaluation

## Project direction

This project is being developed toward adaptive vision-guided robotic manipulation: first a classic camera + inverse-kinematics + PD-control system, then a reinforcement-learning policy, with both approaches measured over randomised trials.

## Notes

- [Lessons 1–4 notebook](notes/lessons-1-4.md)

This is an active learning and research-preparation project, so the code and results will change as new capabilities are added.
