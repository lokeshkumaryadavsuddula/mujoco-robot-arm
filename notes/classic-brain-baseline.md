# Classic-brain baseline — 100 randomised trials

**Date:** 27 December 2026  
**Result:** 100 successful trials out of 100 (**100%**)

## System tested

The classic controller combines:

1. an overhead simulated camera that finds the green cube from its pixels;
2. conversion of the cube's image centre into table coordinates;
3. waist selection with `atan2(y, x)`;
4. reach calculation with `hypot(x, y)`;
5. two-link inverse kinematics for the shoulder, elbow and wrist;
6. PD-controlled joint movement;
7. a lift check after grasping; and
8. one automatic retry, 2 cm lower, if the cube remains on the table.

## Trial setup

- Cube forward position: uniformly randomised from **0.30 m to 0.50 m**
- Cube sideways position: uniformly randomised from **−0.25 m to 0.25 m**
- Positions are measured from the centre of the robot base.
- The target pad is placed at the cube's reach and rotated **1 radian** around the robot.
- A trial succeeds when the cube finishes **within 7 cm** of the pad centre and remains on the table surface.
- The program records true position, camera-estimated position, camera error, final pad distance and success for every trial in `results.csv`.

## Interpretation

This is a strong first baseline for the current simulated tabletop task. It shows that the complete perception-to-action loop worked reliably across the tested randomisation range.

It does **not** yet prove robustness to a wider workspace, different cube colours or sizes, visual clutter, lighting changes, changed friction or mass, camera noise, or placement to a fixed target location. Those are the next failure-boundary tests before comparing this controller with a reinforcement-learning policy.

## Harder test — 1 January 2027

**Result:** 99 successful trials out of 100 (**99%**), repeated at 99/100 under the strict rule.

Changes from the December baseline:

- Cube area widened: `x` 0.28–0.52 m, `y` −0.28–0.28 m. First wider run scored 96/100.
- Failure analysis of that run found a design bug: the pad was rotated 1 radian from the cube position, so for far-left cubes the pad landed beyond the table edge (pad `y` ≈ 0.54–0.57 m, table ends at 0.50 m) and correctly placed cubes fell off the table. The grasp and camera had worked; the target was invalid.
- Fix: the pad is now randomised independently inside a safe zone fully on the table (`x` 0.15–0.35 m, `y` 0.15–0.40 m), and the robot calculates the pad's own waist angle and reach.
- Success rule tightened from within 7 cm to **within 3 cm** of the pad centre, cube still on the table.
- Result with random cube + random pad + 3 cm rule: **99/100**. The single failures were grasp/carry slips (final pad distance ≈ 9–10 cm) with camera error under 0.1 cm, i.e. the remaining failure mode is contact/grasping, not perception.

Lesson recorded: 99% is not 100% — at 1,000 picks a day, a 99% robot fails about 10 times a day. Attacking that last 1% (better grasping, recovery, later learned policies) is the next engineering target.
