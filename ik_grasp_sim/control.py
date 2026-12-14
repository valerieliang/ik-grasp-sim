"""Arm controllers and the force measurement behind the force stop (milestone 4).

Both controllers take the same input, a desired joint vector each physics step,
so the pick trajectories do not depend on which one runs them.

  ServoArm      the joint position servo of milestones 1 to 3.
  ImpedanceArm  torque control. In free space it is a stiff joint-space
                computed-torque tracker, so collision-checked paths are followed
                closely. When compliant it is a Cartesian impedance controller:
                the TCP behaves like a damped spring about the desired pose,
                soft sideways and in rotation so the fingers give way to an
                object they clip, and stiff along the approach axis so they
                still reach grasp depth. A weak joint spring in the null space
                holds the posture.

Gravity is compensated by the model (gravcomp on every robot body). A grasped
object is not, so a compliant arm sags a little under its weight.

The force measurement is the net contact force on the robot, read from the
simulator. It stands in for the external force estimate a Franka computes from
its joint torque sensors, without that estimate's noise and model error.
"""

import mujoco
import numpy as np

# Franka datasheet joint torque limits, N m.
TORQUE_LIMIT = np.array([87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0])

CONTROLLERS = ("servo", "impedance")

# Free-space tracking: acceleration gains (1/s^2, 1/s), critically damped.
JOINT_KP, JOINT_KD = 900.0, 60.0
# Cartesian impedance in the hand frame (z is the approach axis): stiffness in
# N/m and N m/rad, damping in N s/m and N m s/rad. Chosen on seeds 100-159.
STIFFNESS = (100.0, 100.0, 1000.0)
DAMPING = (20.0, 20.0, 63.0)
STIFF_ROT, DAMP_ROT = 10.0, 1.7
# Null-space posture spring, N m/rad and N m s/rad.
STIFF_NULL, DAMP_NULL = 10.0, 2.0


class ServoArm:
    def __init__(self, scene):
        self.d = scene.data
        self.q_des = self.d.qpos[scene.arm_qpos_adr].copy()

    def set_compliant(self, compliant: bool):
        """The position servo has one stiffness."""

    def command(self, q_des):
        self.q_des = np.array(q_des, float)
        self.d.ctrl[:7] = self.q_des


class ImpedanceArm:
    def __init__(self, scene):
        self.m, self.d = scene.model, scene.data
        self.qadr, self.dadr = scene.arm_qpos_adr, scene.arm_dof_adr
        self.site = scene.tcp_site
        self.compliant = False
        self.q_des = self.d.qpos[self.qadr].copy()
        self._ref = mujoco.MjData(self.m)  # forward kinematics of the desired posture
        self._jacp = np.zeros((3, self.m.nv))
        self._jacr = np.zeros((3, self.m.nv))
        self._mass = np.zeros((self.m.nv, self.m.nv))
        _make_torque_actuators(self.m)

    def set_compliant(self, compliant: bool):
        self.compliant = compliant

    def command(self, q_des):
        q_des = np.array(q_des, float)
        qdot_des = (q_des - self.q_des) / self.m.opt.timestep
        self.q_des = q_des
        self.d.ctrl[:7] = np.clip(self.torque(q_des, qdot_des), -TORQUE_LIMIT, TORQUE_LIMIT)

    def torque(self, q_des, qdot_des):
        q = self.d.qpos[self.qadr]
        qdot = self.d.qvel[self.dadr]
        # Coriolis and centrifugal terms; gravity is already cancelled by gravcomp.
        coriolis = self.d.qfrc_bias[self.dadr] - self.d.qfrc_gravcomp[self.dadr]
        # The model's joint damping would make the arm lag a moving reference.
        feedforward = coriolis + self.m.dof_damping[self.dadr] * qdot_des
        if not self.compliant:
            mujoco.mj_fullM(self.m, self.d, self._mass)
            M = self._mass[np.ix_(self.dadr, self.dadr)]
            return M @ (JOINT_KP * (q_des - q) + JOINT_KD * (qdot_des - qdot)) + feedforward
        mujoco.mj_jacSite(self.m, self.d, self._jacp, self._jacr, self.site)
        J = np.vstack([self._jacp[:, self.dadr], self._jacr[:, self.dadr]])
        error, J_des = self._pose_error(q_des)
        verr = J_des @ qdot_des - J @ qdot
        R = self.d.site_xmat[self.site].reshape(3, 3)
        force = R @ (np.multiply(STIFFNESS, R.T @ error[:3]) + np.multiply(DAMPING, R.T @ verr[:3]))
        moment = STIFF_ROT * error[3:] + DAMP_ROT * verr[3:]
        wrench = np.concatenate([force, moment])
        null = np.eye(7) - np.linalg.pinv(J) @ J
        posture = STIFF_NULL * (q_des - q) - DAMP_NULL * qdot
        return J.T @ wrench + null @ posture + feedforward

    def _pose_error(self, q_des):
        """6D error from the current TCP pose to the pose at q_des, and the Jacobian there."""
        ref = self._ref
        ref.qpos[:] = self.d.qpos
        ref.qpos[self.qadr] = q_des
        mujoco.mj_kinematics(self.m, ref)
        mujoco.mj_comPos(self.m, ref)
        jacp, jacr = np.zeros((3, self.m.nv)), np.zeros((3, self.m.nv))
        mujoco.mj_jacSite(self.m, ref, jacp, jacr, self.site)
        pos = self.d.site_xpos[self.site]
        rot = self.d.site_xmat[self.site].reshape(3, 3)
        r_err = ref.site_xmat[self.site].reshape(3, 3) @ rot.T
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, r_err.ravel())
        e_rot = np.zeros(3)
        mujoco.mju_quat2Vel(e_rot, quat, 1.0)
        J_des = np.vstack([jacp[:, self.dadr], jacr[:, self.dadr]])
        return np.concatenate([ref.site_xpos[self.site] - pos, e_rot]), J_des


def _make_torque_actuators(model: mujoco.MjModel):
    """Turn the seven arm position servos into torque motors (idempotent).

    Done on the compiled model, after the scene has settled, so servo and
    impedance trials with one seed start from identical scenes.
    """
    for i in range(7):
        a = model.actuator(f"act{i + 1}").id
        model.actuator_gaintype[a] = mujoco.mjtGain.mjGAIN_FIXED
        model.actuator_biastype[a] = mujoco.mjtBias.mjBIAS_NONE
        model.actuator_gainprm[a, :3] = [1.0, 0.0, 0.0]
        model.actuator_biasprm[a, :3] = 0.0
        model.actuator_ctrlrange[a] = [-TORQUE_LIMIT[i], TORQUE_LIMIT[i]]
        model.actuator_forcerange[a] = [-TORQUE_LIMIT[i], TORQUE_LIMIT[i]]


def make_arm(name: str, scene):
    if name == "servo":
        return ServoArm(scene)
    if name == "impedance":
        return ImpedanceArm(scene)
    raise ValueError(f"unknown controller {name!r}; choose from {CONTROLLERS}")


def contact_force(scene) -> float:
    """Magnitude of the net contact force on the robot, in newtons."""
    m, d = scene.model, scene.data
    robot = scene.robot_geom_ids
    total = np.zeros(3)
    wrench = np.zeros(6)
    for i, c in enumerate(d.contact[: d.ncon]):
        first, second = c.geom1 in robot, c.geom2 in robot
        if first == second:
            continue
        mujoco.mj_contactForce(m, d, i, wrench)
        # The contact-frame force acts on geom2, in the frame whose rows are c.frame.
        force = c.frame.reshape(3, 3).T @ wrench[:3]
        total += force if second else -force
    return float(np.linalg.norm(total))

