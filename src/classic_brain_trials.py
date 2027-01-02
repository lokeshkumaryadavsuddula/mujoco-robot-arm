"""Classic-brain evaluation for the MuJoCo robot arm.

Each trial places the cube and the target pad at random table positions
(the pad only inside a safe zone fully on the table). An overhead camera
estimates the cube position from green pixels, inverse kinematics calculates
the arm angles, PD-controlled joints execute the pick, and the controller
checks the lift and retries once if the cube stayed on the table.

The default run evaluates 100 randomised trials and appends per-trial results
to results.csv.
"""

import csv
import math
import os
import random

import mujoco
import numpy as np

NUMBER_OF_TRIALS = 100

XML = """
<mujoco model="loki camera arm">
  <option gravity="0 0 -9.81" timestep="0.001" integrator="implicitfast"/>
  <visual>
    <headlight diffuse="0.8 0.8 0.8" ambient="0.3 0.3 0.3"/>
  </visual>
  <worldbody>
    <light pos="0 0 3" dir="0 0 -1"/>
    <!-- THE CAMERA: fixed above the table, looking straight down.
         pos = where it is. xyaxes = which way it faces.
         fovy = how wide it can see (45 degrees). -->
    <camera name="top_camera" pos="0.30 0.10 1.60"
            xyaxes="1 0 0 0 1 0" fovy="45"/>
    <geom name="floor" type="plane" size="2 2 0.1" rgba="0.8 0.8 0.8 1"/>
    <geom name="base" type="cylinder" pos="0 0 0.25" size="0.09 0.25" rgba="0.2 0.2 0.2 1"/>
    <geom name="table" type="box" pos="0.3 0.1 0.2" size="0.4 0.4 0.2" rgba="0.6 0.45 0.3 1"/>
    <geom name="target_pad" type="cylinder" pos="0.189 0.294 0.405" size="0.06 0.005" rgba="0.2 0.3 0.9 1"/>
    <body name="cube" pos="0.35 0 0.425">
      <freejoint name="cube_free"/>
      <!-- Pure green, so the camera can find it easily. -->
      <geom name="cube_geom" type="box" size="0.025 0.025 0.025" mass="0.05" friction="1.2 0.02 0.001" rgba="0 1 0 1"/>
    </body>
    <body name="waist" pos="0 0 0.5">
      <joint name="waist" type="hinge" axis="0 0 1" damping="0.1"/>
      <geom name="turret" type="cylinder" pos="0 0 0.03" size="0.07 0.03" mass="0.3" rgba="0.9 0.6 0.1 1"/>
      <body name="upper_arm" pos="0 0 0.06">
        <joint name="shoulder" type="hinge" axis="0 1 0" damping="0.1"/>
        <geom name="upper" type="capsule" fromto="0 0 0 0 0 0.4" size="0.035" mass="0.6" rgba="0.2 0.4 0.9 1"/>
        <body name="forearm" pos="0 0 0.4">
          <joint name="elbow" type="hinge" axis="0 1 0" damping="0.1"/>
          <!-- Forearm is purple now, so it cannot be confused
               with the green cube in the picture. -->
          <geom name="fore" type="capsule" fromto="0 0 0 0 0 0.35" size="0.03" mass="0.4" rgba="0.6 0.2 0.8 1"/>
          <body name="wrist" pos="0 0 0.35">
            <joint name="wrist_pitch" type="hinge" axis="0 1 0" damping="0.05"/>
            <geom name="palm" type="box" pos="0 0 0.03" size="0.05 0.09 0.03" mass="0.15" rgba="0.9 0.2 0.2 1"/>
            <geom name="finger_rail" type="box" pos="0 0 0.065" size="0.02 0.09 0.012" mass="0.02" rgba="0.3 0.3 0.3 1"/>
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
pad_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "target_pad")

L1, L2 = 0.40, 0.35
SHOULDER_Z = 0.56

def angles_for(x, z):
    dz = z - SHOULDER_Z
    distance = math.hypot(x, dz)
    cos_elbow = (distance**2 - L1**2 - L2**2) / (2 * L1 * L2)
    elbow = math.acos(max(-1.0, min(1.0, cos_elbow)))
    shoulder = math.atan2(x, dz) - math.atan2(L2 * math.sin(elbow),
                                              L1 + L2 * math.cos(elbow))
    wrist = math.pi - shoulder - elbow
    return shoulder, elbow, wrist

def blend(a, b, t):
    t = max(0.0, min(1.0, t))
    t = t * t * (3 - 2 * t)
    return [x + (y - x) * t for x, y in zip(a, b)]

CAM_X, CAM_Y, CAM_Z = 0.30, 0.10, 1.60
IMG_W, IMG_H = 640, 480
renderer = mujoco.Renderer(model, height=IMG_H, width=IMG_W)

def camera_estimate(true_x, true_y):
    """Find the green cube in a camera picture. Returns est x, y."""
    renderer.update_scene(data, camera="top_camera")
    image = renderer.render()
    red = image[:, :, 0].astype(int)
    green = image[:, :, 1].astype(int)
    blue = image[:, :, 2].astype(int)
    mask = (green > 100) & (green > red + 50) & (green > blue + 50)
    rows, cols = np.where(mask)
    centre_row, centre_col = rows.mean(), cols.mean()
    span_y = 2 * (CAM_Z - 0.45) * math.tan(math.radians(45 / 2))
    span_x = span_y * IMG_W / IMG_H
    est_x = CAM_X + (centre_col / IMG_W - 0.5) * span_x
    est_y = CAM_Y - (centre_row / IMG_H - 0.5) * span_y
    return est_x, est_y

def run_one_trial():
    """One random cube, camera finds it, pick, check, retry, place."""
    mujoco.mj_resetData(model, data)
    true_x = random.uniform(0.28, 0.52)
    true_y = random.uniform(-0.28, 0.28)
    data.qpos[0], data.qpos[1] = true_x, true_y
    mujoco.mj_forward(model, data)

    est_x, est_y = camera_estimate(true_x, true_y)
    error_cm = 100 * math.hypot(est_x - true_x, est_y - true_y)

    waist = math.atan2(est_y, est_x)
    reach = math.hypot(est_x, est_y)
    hover, grasp = angles_for(reach, 0.71), angles_for(reach, 0.56)
    HOME  = [0.0, 0.0, 0.0, 0.0]
    HOVER = [waist, *hover]
    GRASP = [waist, *grasp]
    PAD_X = random.uniform(0.15, 0.35)
    PAD_Y = random.uniform(0.15, 0.40)
    pad_waist = math.atan2(PAD_Y, PAD_X)
    pad_reach = math.hypot(PAD_X, PAD_Y)
    TURN  = [pad_waist, *angles_for(pad_reach, 0.71)]
    PLACE = [pad_waist, *angles_for(pad_reach, 0.56)]
    GRASP2 = [waist, *angles_for(reach, 0.54)]
    PLACE2 = [pad_waist, *angles_for(pad_reach, 0.58)]
    model.geom_pos[pad_id] = [PAD_X, PAD_Y, 0.405]
    mujoco.mj_forward(model, data)

    state = {"retry": False, "checked": False, "end": 15}

    def pose_at(t):
        if t < 2:  return blend(HOME, HOVER, t / 2), 0.04
        if t < 4:  return blend(HOVER, GRASP, (t - 2) / 2), 0.04
        if t < 5:  return GRASP, 0.04 - 0.05 * (t - 4)
        if t < 7:  return blend(GRASP, HOVER, (t - 5) / 2), -0.01
        if not state["retry"]:
            if t < 9:  return blend(HOVER, TURN, (t - 7) / 2), -0.01
            if t < 11: return blend(TURN, PLACE, (t - 9) / 2), -0.01
            if t < 12: return PLACE, -0.01 + 0.05 * (t - 11)
            if t < 14: return blend(PLACE, TURN, (t - 12) / 2), 0.04
            return TURN, 0.04
        if t < 8:  return HOVER, 0.04
        if t < 10: return blend(HOVER, GRASP2, (t - 8) / 2), 0.04
        if t < 11: return GRASP2, 0.04 - 0.05 * (t - 10)
        if t < 13: return blend(GRASP2, HOVER, (t - 11) / 2), -0.01
        if t < 15: return blend(HOVER, TURN, (t - 13) / 2), -0.01
        if t < 17: return blend(TURN, PLACE2, (t - 15) / 2), -0.01
        if t < 18: return PLACE2, -0.01 + 0.05 * (t - 17)
        if t < 20: return blend(PLACE2, TURN, (t - 18) / 2), 0.04
        return TURN, 0.04

    while data.time < state["end"]:
        if not state["checked"] and data.time >= 7:
            state["checked"] = True
            if data.qpos[2] <= 0.50:      # cube stayed on table
                state["retry"] = True
                state["end"] = 20
        pose, finger = pose_at(data.time)
        data.ctrl[:] = pose + [finger, finger]
        mujoco.mj_step(model, data)

    pad_x, pad_y = model.geom_pos[pad_id][0], model.geom_pos[pad_id][1]
    pad_cm = 100 * math.hypot(data.qpos[0] - pad_x, data.qpos[1] - pad_y)
    success = pad_cm < 3 and data.qpos[2] > 0.40
    return true_x, true_y, est_x, est_y, error_cm, pad_cm, success, state["retry"]

# === THE LOOP: repeat the trial, count honestly ===
successes = 0
rows = []
for trial in range(1, NUMBER_OF_TRIALS + 1):
    tx, ty, ex, ey, err, pad_cm, ok, retried = run_one_trial()
    successes += int(ok)
    rows.append([f"{tx:.3f}", f"{ty:.3f}", f"{ex:.3f}", f"{ey:.3f}",
                 f"{err:.2f}", f"{pad_cm:.1f}", int(ok)])
    print(f"Trial {trial:2d}: camera error {err:.2f} cm, "
          f"pad distance {pad_cm:.1f} cm"
          f"{' (retried)' if retried else ''} -> "
          f"{'SUCCESS' if ok else 'FAIL'}")

renderer.close()

rate = 100 * successes / NUMBER_OF_TRIALS
print(f"\nCLASSIC BRAIN SCORE: {successes}/{NUMBER_OF_TRIALS} = {rate:.0f}% success")

try:
    new_file = not os.path.exists("results.csv")
    with open("results.csv", "a", newline="") as f:
        writer = csv.writer(f)
        if new_file:
            writer.writerow(["true_x", "true_y", "est_x", "est_y",
                             "camera_error_cm", "pad_distance_cm", "success"])
        writer.writerows(rows)
    print("All trials saved to results.csv")
except PermissionError:
    print("Could not save: results.csv is open in Excel. Close Excel and run again.")
