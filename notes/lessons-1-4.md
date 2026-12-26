# My MuJoCo Notebook — Lessons 1 to 4
*26 December 2026 · Loki's sim-first robotics path*

You started today from zero. By this evening you had built a falling box, a swinging pendulum, and a motorised robot joint you tuned yourself. This page is only what you need to remember. Everything else is safe to copy.

## Lesson 1 — A world with gravity
**Understand this**
- `body` = a solid object. Robot links will be bodies.
- `geom` = the object's shape (floor, box, later gripper fingers and cube).
- `pos="0 0 1"` = the object's address: x, y, and height z, in metres.
- `freejoint` = the object can move any way, like the falling box.

**Just copy:** lights, colours (`rgba`), exact spelling.

**You proved:** the red box fell and landed on the floor. Your first physics world worked.

## Lesson 2 — You change the world
**Understand this**
- The third number in `pos` is height. `pos="0 0 3"` starts the box at 3 metres.
- Gravity keeps speeding a falling object up. Higher drop = faster, harder landing (about 4.4 m/s from 1 m, about 7.7 m/s from 3 m).

**You proved:** you predicted "faster landing" before running it, and you were right. Predicting first, then testing, is the real skill.

## Lesson 3 — Your first robot joint
**Understand this**
- A **hinge joint** turns around one axis only, like your elbow. A robot arm is hinges chained together.
- `axis="0 1 0"` chooses which way it rotates.
- `damping` = friction inside the joint. It steals a little energy every swing.

**You proved:** the swings got smaller and the ball stopped hanging straight down, exactly as damping + gravity predict.

## Lesson 4 — A motor on the joint (PD control)
**Understand this — this is inside almost every robot joint**
- An **actuator** is the motor. A **position** motor takes a target angle and holds the joint there against gravity.
- Angles are in **radians**: 0 = straight down, 0.79 ≈ 45°, 1.57 ≈ 90°.
- Target angle ≠ actual angle. With `kp="30"` your motor said 0.754 but the hinge only reached 0.633 — gravity made it sag.
- `kp` = stiffness. Raising it to 100 closed your gap from about 0.12 to about 0.04.
- `kv` = shock absorber. Adding `kv="5"` removed the vibration completely.
- `kp` + `kv` together = **PD control**. You tuned it with your own numbers.

## The one rule for code
Copy the spelling freely. Understand the idea. For every new piece of code, ask: *"Will I need this idea in a future project?"* If yes, learn it. If no, copy it and move on.

## Where you are
You kept going after this notebook was first prepared and finished Lesson 11 the same day: your arm can now turn toward a cube placed anywhere on the table and pick it using inverse kinematics. This page remains your Lessons 1–4 foundation record.
