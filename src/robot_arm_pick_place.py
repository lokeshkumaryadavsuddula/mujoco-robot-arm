# Lesson 11: cube anywhere on the table (x and y).
# Waist turns to face it; inverse kinematics does the rest.
#
# UNDERSTAND THIS (necessary for all future projects):
#   data.ctrl[...] = the target angles you command, one per motor.
#   The order is: waist, shoulder, elbow, wrist, left finger, right finger.
#   Finger targets are distances in metres, not angles:
#   0.04 = finger pushed out (gripper open),
#   -0.02 = finger pulled in past its start (gripper fully closed).
#   Change those four numbers, save, run again, and the arm obeys.
#   This is exactly what the RL brain will do later, automatically.
#
# JUST COPY THIS: everything else in this file for now.

import math
import time

import mujoco
import mujoco.viewer

XML = """
<mujoco model="loki four joint arm">
  <option gravity="0 0 -9.81" timestep="0.001" integrator="implicitfast"/>
  <visual>
    <headlight diffuse="0.8 0.8 0.8" ambient="0.3 0.3 0.3"/>
  </visual>
  <worldbody>
    <light pos="0 0 3" dir="0 0 -1"/>
    <geom name="floor" type="plane" size="2 2 0.1" rgba="0.8 0.8 0.8 1"/>
    <geom name="base" type="cylinder" pos="0 0 0.25" size="0.09 0.25" rgba="0.2 0.2 0.2 1"/>
    <!-- TABLE and CUBE: the cube has a freejoint, so physics can
         move it anywhere: it can be grasped, lifted and dropped. -->
    <geom name="table" type="box" pos="0.3 0.1 0.2" size="0.4 0.4 0.2" rgba="0.6 0.45 0.3 1"/>
    <geom name="target_pad" type="cylinder" pos="0.189 0.294 0.405" size="0.06 0.005" rgba="0.2 0.3 0.9 1"/>
    <body name="cube" pos="0.35 0 0.425">
      <freejoint name="cube_free"/>
      <geom name="cube_geom" type="box" size="0.025 0.025 0.025" mass="0.05" friction="1.2 0.02 0.001" rgba="0.2 0.8 0.2 1"/>
    </body>
    <body name="waist" pos="0 0 0.5">
      <joint name="waist" type="hinge" axis="0 0 1" damping="0.1"/>
      <geom name="turret" type="cylinder" pos="0 0 0.03" size="0.07 0.03" mass="0.3" rgba="0.9 0.6 0.1 1"/>
      <body name="upper_arm" pos="0 0 0.06">
        <joint name="shoulder" type="hinge" axis="0 1 0" damping="0.1"/>
        <geom name="upper" type="capsule" fromto="0 0 0 0 0 0.4" size="0.035" mass="0.6" rgba="0.2 0.4 0.9 1"/>
        <body name="forearm" pos="0 0 0.4">
          <joint name="elbow" type="hinge" axis="0 1 0" damping="0.1"/>
          <geom name="fore" type="capsule" fromto="0 0 0 0 0 0.35" size="0.03" mass="0.4" rgba="0.1 0.7 0.4 1"/>
          <body name="wrist" pos="0 0 0.35">
            <joint name="wrist_pitch" type="hinge" axis="0 1 0" damping="0.05"/>
            <geom name="palm" type="box" pos="0 0 0.03" size="0.05 0.09 0.03" mass="0.15" rgba="0.9 0.2 0.2 1"/>
            <geom name="finger_rail" type="box" pos="0 0 0.065" size="0.02 0.09 0.012" mass="0.02" rgba="0.3 0.3 0.3 1"/>
            <!-- GRIPPER FINGERS: slide joints, not hinges.
                 A slide joint moves in a straight line instead of
                 rotating. Each finger slides sideways to open and
                 close the gripper. -->
            <body name="finger_left" pos="0 0.035 0.06">
              <joint name="finger_left_slide" type="slide" axis="0 1 0" damping="0.05"/>
              <geom name="finger_left_geom" type="box" pos="0 0 0.05" size="0.012 0.008 0.05" mass="0.03" friction="1.2 0.02 0.001" rgba="1 0.8 0 1"/>
            </body>
            <body name="finger_right" pos="0 -0.035 0.06">
              <joint name="finger_right_slide" type="slide" axis="0 -1 0" damping="0.05"/>
              <geom name="finger_right_geom" type="box" pos="0 0 0.05" size="0.012 0.008 0.05" mass="0.03" friction="1.2 0.02 0.001" rgba="1 0.8 0 1"/>
            </body>
          </body>
        </body>
      </body>
    </body>
  </worldbody>
  <actuator>
    <position name="waist_motor" joint="waist" kp="80" kv="6" ctrlrange="-3.14 3.14"/>
    <position name="shoulder_motor" joint="shoulder" kp="80" kv="6" ctrlrange="-2.6 2.6"/>
    <position name="elbow_motor" joint="elbow" kp="50" kv="4" ctrlrange="-2.6 2.6"/>
    <position name="wrist_motor" joint="wrist_pitch" kp="25" kv="2" ctrlrange="-2.6 2.6"/>
    <position name="finger_left_motor" joint="finger_left_slide" kp="60" kv="3" ctrlrange="-0.025 0.04"/>
    <position name="finger_right_motor" joint="finger_right_slide" kp="60" kv="3" ctrlrange="-0.025 0.04"/>
  </actuator>
</mujoco>
"""

model = mujoco.MjModel.from_xml_string(XML)
data = mujoco.MjData(model)

# === INVERSE KINEMATICS ===
# Forward kinematics (Lesson 5): angles in -> hand position out.
# Inverse kinematics: hand position in -> angles out.
# The shoulder, elbow and wrist form a triangle with the target.
# Upper arm length L1 = 0.40 m, forearm length L2 = 0.35 m.
# Shoulder height = 0.56 m. Wrist target height for grasp = 0.56 m,
# hover = 0.71 m (15 cm above grasp).
L1, L2 = 0.40, 0.35
SHOULDER_Z = 0.56

def angles_for(x, z):
    # x = how far forward, z = height of the wrist.
    dz = z - SHOULDER_Z
    distance = math.hypot(x, dz)
    # Elbow angle from the law of cosines (triangle rule).
    cos_elbow = (distance**2 - L1**2 - L2**2) / (2 * L1 * L2)
    elbow = math.acos(max(-1.0, min(1.0, cos_elbow)))
    # Shoulder angle: direction to target, corrected for elbow bend.
    shoulder = math.atan2(x, dz) - math.atan2(L2 * math.sin(elbow),
                                              L1 + L2 * math.cos(elbow))
    # Wrist makes the fingers point straight down:
    # shoulder + elbow + wrist must equal pi (180 degrees).
    wrist = math.pi - shoulder - elbow
    return shoulder, elbow, wrist

# === THE TWO NUMBERS YOU CHANGE ===
CUBE_X = 0.42    # forward distance from robot, metres
CUBE_Y = -0.18   # sideways: + = left, - = right
# ==================================

# Waist angle: turn to face the cube.
# atan2(y, x) = "what angle points at this x,y position?"
WAIST = math.atan2(CUBE_Y, CUBE_X)
# Reach distance: straight-line distance on the table (Pythagoras).
REACH = math.hypot(CUBE_X, CUBE_Y)
print("Cube at x,y =", CUBE_X, CUBE_Y, "| waist angle:", round(WAIST, 3),
      "| reach:", round(REACH, 3))

hover = angles_for(REACH, 0.71)
grasp = angles_for(REACH, 0.56)
print("Hover angles (shoulder, elbow, wrist):", [round(a, 3) for a in hover])
print("Grasp angles (shoulder, elbow, wrist):", [round(a, 3) for a in grasp])

HOME  = [0.0, 0.0, 0.0, 0.0]
HOVER = [WAIST, *hover]
GRASP = [WAIST, *grasp]
TURN  = [WAIST + 1.0, *hover]
PLACE = [WAIST + 1.0, *grasp]

# Put the cube and blue pad at the matching places automatically.
data.qpos[0] = CUBE_X
data.qpos[1] = CUBE_Y
pad_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "target_pad")
model.geom_pos[pad_id] = [REACH * math.cos(WAIST + 1.0), REACH * math.sin(WAIST + 1.0), 0.405]
mujoco.mj_forward(model, data)

def blend(a, b, t):
    # Smooth start and stop between two poses.
    t = max(0.0, min(1.0, t))
    t = t * t * (3 - 2 * t)
    return [x + (y - x) * t for x, y in zip(a, b)]

def pose_at(time):
    # The pick-and-place sequence, second by second.
    if time < 2:   return blend(HOME, HOVER, time / 2), 0.04
    if time < 4:   return blend(HOVER, GRASP, (time - 2) / 2), 0.04
    if time < 5:   return GRASP, 0.04 - 0.05 * (time - 4)   # close on cube
    if time < 7:   return blend(GRASP, HOVER, (time - 5) / 2), -0.01
    if time < 9:   return blend(HOVER, TURN, (time - 7) / 2), -0.01
    if time < 11:  return blend(TURN, PLACE, (time - 9) / 2), -0.01
    if time < 12:  return PLACE, -0.01 + 0.05 * (time - 11)  # open on pad
    if time < 14:  return blend(PLACE, TURN, (time - 12) / 2), 0.04
    return TURN, 0.04

with mujoco.viewer.launch_passive(model, data) as viewer:
    while viewer.is_running():
        # Command the target angles again on EVERY step.
        # The viewer's own sliders keep trying to reset them to 0;
        # re-commanding every step is how real robot code works too:
        # the brain repeats its order hundreds of times per second.
        # Move the target smoothly from 0 to TARGET over 2 seconds.
        # Jumping instantly to a far target can make the physics
        # explode (the NaN warning). Real robots ramp their targets
        # too; this smooth path is called a trajectory.
        pose, finger = pose_at(data.time)
        data.ctrl[:] = pose + [finger, finger]
        mujoco.mj_step(model, data)
        viewer.sync()
        time.sleep(model.opt.timestep)
