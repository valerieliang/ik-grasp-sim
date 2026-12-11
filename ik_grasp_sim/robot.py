"""Franka Panda arm and hand as MJCF.

Kinematics follow the joint origins of Franka's URDF (franka_description), so
joint angles mean the same thing as on the real arm. Link geometry is a set of
capsules and boxes, not the meshes: milestone 1 needs correct kinematics and
reasonable collision volumes, not looks. Swapping in the MuJoCo Menagerie model
is a later step.

Collision bits: robot geoms use contype=2, conaffinity=1; world and objects use
contype=1, conaffinity=3. So robot geoms touch the world and objects but never
each other.
"""

import numpy as np

JOINT_NAMES = [f"joint{i}" for i in range(1, 8)]
JOINT_LOWER = np.array([-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973])
JOINT_UPPER = np.array([2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973])
HOME_Q = np.array([0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785])

# Hand geometry (metres). TCP is the point midway between the fingertip pads.
HAND_TCP_OFFSET = 0.1034  # hand frame origin -> TCP along hand z
FINGER_MAX = 0.04  # per finger, so 8 cm maximum opening
PAD_HALF = np.array([0.0110, 0.0050, 0.0120])  # pad box half sizes (x, y, z)
PALM_HALF = np.array([0.0300, 0.1000, 0.0290])  # palm box, centred at hand z=0.029

KP = [4500, 4500, 3500, 3500, 2000, 2000, 2000]
KV = [450, 450, 350, 350, 200, 200, 200]

ROBOT_GEOM = 'contype="2" conaffinity="1"'
VISUAL_ONLY = 'contype="0" conaffinity="0"'


def panda_mjcf() -> tuple[str, str, str, str]:
    """Return (worldbody, actuators, tendons, equality+contact) XML snippets."""
    h = np.pi / 2
    body = f"""
    <body name="link0" pos="0 0 0">
      <geom type="cylinder" size="0.06 0.07" pos="0 0 0.07" rgba="0.9 0.9 0.9 1" {VISUAL_ONLY}/>
      <body name="link1" pos="0 0 0.333" gravcomp="1">
        <inertial pos="0 -0.04 -0.05" mass="2.7" diaginertia="0.02 0.02 0.006"/>
        <joint name="joint1" range="{JOINT_LOWER[0]} {JOINT_UPPER[0]}"/>
        <geom type="capsule" fromto="0 0 -0.19 0 0 -0.03" size="0.06" rgba="0.9 0.9 0.9 1" {ROBOT_GEOM}/>
        <body name="link2" euler="{-h} 0 0" gravcomp="1">
          <inertial pos="0 -0.07 0.03" mass="2.73" diaginertia="0.02 0.006 0.02"/>
          <joint name="joint2" range="{JOINT_LOWER[1]} {JOINT_UPPER[1]}"/>
          <geom type="capsule" fromto="0 0 -0.06 0 0 0.06" size="0.06" rgba="0.9 0.9 0.9 1" {ROBOT_GEOM}/>
          <geom type="capsule" fromto="0 0 0 0 -0.21 0" size="0.055" rgba="0.9 0.9 0.9 1" {ROBOT_GEOM}/>
          <body name="link3" pos="0 -0.316 0" euler="{h} 0 0" gravcomp="1">
            <inertial pos="0.04 0.02 -0.07" mass="2.04" diaginertia="0.01 0.01 0.004"/>
            <joint name="joint3" range="{JOINT_LOWER[2]} {JOINT_UPPER[2]}"/>
            <geom type="capsule" fromto="0 0 -0.15 0 0 -0.02" size="0.055" rgba="0.9 0.9 0.9 1" {ROBOT_GEOM}/>
            <body name="link4" pos="0.0825 0 0" euler="{h} 0 0" gravcomp="1">
              <inertial pos="-0.05 0.04 0.03" mass="2.08" diaginertia="0.01 0.01 0.004"/>
              <joint name="joint4" range="{JOINT_LOWER[3]} {JOINT_UPPER[3]}"/>
              <geom type="capsule" fromto="0 0 -0.05 0 0 0.05" size="0.055" rgba="0.9 0.9 0.9 1" {ROBOT_GEOM}/>
              <geom type="capsule" fromto="-0.0825 0.02 0 -0.0825 0.25 0" size="0.05" rgba="0.9 0.9 0.9 1" {ROBOT_GEOM}/>
              <body name="link5" pos="-0.0825 0.384 0" euler="{-h} 0 0" gravcomp="1">
                <inertial pos="0 0.04 -0.11" mass="3.0" diaginertia="0.03 0.03 0.005"/>
                <joint name="joint5" range="{JOINT_LOWER[4]} {JOINT_UPPER[4]}"/>
                <geom type="capsule" fromto="0 0 -0.22 0 0 -0.04" size="0.05" rgba="0.9 0.9 0.9 1" {ROBOT_GEOM}/>
                <geom type="capsule" fromto="0 0.06 -0.1 0 0.06 -0.02" size="0.035" rgba="0.9 0.9 0.9 1" {ROBOT_GEOM}/>
                <body name="link6" euler="{h} 0 0" gravcomp="1">
                  <inertial pos="0.06 0 0.01" mass="1.5" diaginertia="0.002 0.004 0.005"/>
                  <joint name="joint6" range="{JOINT_LOWER[5]} {JOINT_UPPER[5]}"/>
                  <geom type="capsule" fromto="0 0 -0.04 0 0 0.02" size="0.05" rgba="0.9 0.9 0.9 1" {ROBOT_GEOM}/>
                  <geom type="capsule" fromto="0 0 0 0.088 0 0" size="0.045" rgba="0.9 0.9 0.9 1" {ROBOT_GEOM}/>
                  <body name="link7" pos="0.088 0 0" euler="{h} 0 0" gravcomp="1">
                    <inertial pos="0 0 0.08" mass="0.7" diaginertia="0.001 0.001 0.001"/>
                    <joint name="joint7" range="{JOINT_LOWER[6]} {JOINT_UPPER[6]}"/>
                    <geom type="cylinder" fromto="0 0 0 0 0 0.09" size="0.045" rgba="0.25 0.25 0.25 1" {ROBOT_GEOM}/>
                    <body name="hand" pos="0 0 0.107" euler="0 0 {-np.pi / 4}" gravcomp="1">
                      <inertial pos="0 0 0.04" mass="0.73" diaginertia="0.002 0.0005 0.002"/>
                      <geom name="palm" type="box" size="{PALM_HALF[0]} {PALM_HALF[1]} {PALM_HALF[2]}" pos="0 0 0.029" rgba="0.95 0.95 0.95 1" {ROBOT_GEOM}/>
                      <site name="tcp" pos="0 0 {HAND_TCP_OFFSET}" size="0.005" rgba="1 0 0 1"/>
                      <body name="left_finger" pos="0 0 0.0584" gravcomp="1">
                        <inertial pos="0 0.01 0.03" mass="0.05" diaginertia="1e-5 1e-5 1e-5"/>
                        <joint name="finger_left" type="slide" axis="0 1 0" range="0 {FINGER_MAX}" damping="10" armature="0.1"/>
                        <geom name="left_stem" type="box" size="0.0105 0.0085 0.0165" pos="0 0.0085 0.0165" rgba="0.2 0.2 0.2 1" {ROBOT_GEOM}/>
                        <geom name="left_pad" type="box" size="{PAD_HALF[0]} {PAD_HALF[1]} {PAD_HALF[2]}" pos="0 {PAD_HALF[1]} {HAND_TCP_OFFSET - 0.0584}" friction="1.5 0.02 0.002" condim="4" solref="0.005 1" solimp="0.95 0.99 0.001" rgba="0.1 0.1 0.1 1" {ROBOT_GEOM}/>
                      </body>
                      <body name="right_finger" pos="0 0 0.0584" gravcomp="1">
                        <inertial pos="0 -0.01 0.03" mass="0.05" diaginertia="1e-5 1e-5 1e-5"/>
                        <joint name="finger_right" type="slide" axis="0 -1 0" range="0 {FINGER_MAX}" damping="10" armature="0.1"/>
                        <geom name="right_stem" type="box" size="0.0105 0.0085 0.0165" pos="0 -0.0085 0.0165" rgba="0.2 0.2 0.2 1" {ROBOT_GEOM}/>
                        <geom name="right_pad" type="box" size="{PAD_HALF[0]} {PAD_HALF[1]} {PAD_HALF[2]}" pos="0 {-PAD_HALF[1]} {HAND_TCP_OFFSET - 0.0584}" friction="1.5 0.02 0.002" condim="4" solref="0.005 1" solimp="0.95 0.99 0.001" rgba="0.1 0.1 0.1 1" {ROBOT_GEOM}/>
                      </body>
                    </body>
                  </body>
                </body>
              </body>
            </body>
          </body>
        </body>
      </body>
    </body>"""
    act = "\n".join(
        f'    <position name="act{i + 1}" joint="joint{i + 1}" kp="{KP[i]}" kv="{KV[i]}" '
        f'ctrlrange="{JOINT_LOWER[i]} {JOINT_UPPER[i]}" forcerange="-200 200"/>'
        for i in range(7)
    )
    # Gripper: one position actuator on the mean finger opening, force-limited
    # like the real hand (70 N continuous per the datasheet, rounded up).
    act += (
        '\n    <position name="gripper" tendon="split" kp="2500" kv="40" '
        f'ctrlrange="0 {FINGER_MAX}" forcerange="-80 80"/>'
    )
    tendon = """
    <fixed name="split">
      <joint joint="finger_left" coef="0.5"/>
      <joint joint="finger_right" coef="0.5"/>
    </fixed>"""
    equality = '<joint joint1="finger_left" joint2="finger_right" polycoef="0 1 0 0 0" solref="0.005 1"/>'
    return body, act, tendon, equality
