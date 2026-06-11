"""Ruckig online trajectory interpolator for UR5 Cartesian control.

Ruckig internally uses RPY (roll/pitch/yaw) for rotation to avoid axis-angle
discontinuities.  External interface is axis-angle (UR5 native format).
"""

import numpy as np


def _axis_angle_to_matrix(r):
    theta = float(np.linalg.norm(r))
    if theta < 1e-15:
        return np.eye(3)
    ux, uy, uz = np.array(r) / theta
    ct = np.cos(theta)
    st = np.sin(theta)
    R = np.array([
        [ct + ux*ux*(1-ct),     ux*uy*(1-ct) - uz*st,  ux*uz*(1-ct) + uy*st],
        [uy*ux*(1-ct) + uz*st,  ct + uy*uy*(1-ct),     uy*uz*(1-ct) - ux*st],
        [uz*ux*(1-ct) - uy*st,  uz*uy*(1-ct) + ux*st,  ct + uz*uz*(1-ct)],
    ])
    return R


def _matrix_to_rpy_zyx(R):
    pitch = -np.arcsin(float(np.clip(R[2, 0], -1.0, 1.0)))
    roll = float(np.arctan2(R[2, 1], R[2, 2]))
    yaw = float(np.arctan2(R[1, 0], R[0, 0]))
    return [roll, pitch, yaw]


def _rpy_zyx_to_matrix(roll, pitch, yaw):
    sr, cr = np.sin(roll), np.cos(roll)
    sp, cp = np.sin(pitch), np.cos(pitch)
    sy, cy = np.sin(yaw), np.cos(yaw)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return Rz @ Ry @ Rx


def _matrix_to_axis_angle(R, eps=1e-12):
    tr = float(np.clip(R[0,0]+R[1,1]+R[2,2], -1.0, 3.0))
    theta = np.arccos((tr-1.0)/2.0)
    if abs(theta) < eps:
        return [0.0, 0.0, 0.0]
    denom = 2.0 * np.sin(theta)
    if abs(denom) < eps:
        diag = np.array([R[0,0], R[1,1], R[2,2]])
        i = int(np.argmax(diag))
        axis = np.zeros(3)
        axis[i] = np.sqrt((diag[i]+1)/2.0)
        if i == 0:
            axis[1] = R[1,0]/(2*axis[0])
            axis[2] = R[2,0]/(2*axis[0])
        elif i == 1:
            axis[0] = R[0,1]/(2*axis[1])
            axis[2] = R[2,1]/(2*axis[1])
        else:
            axis[0] = R[0,2]/(2*axis[2])
            axis[1] = R[1,2]/(2*axis[2])
        return list(theta * axis)
    rx = (R[2,1]-R[1,2])/denom
    ry = (R[0,2]-R[2,0])/denom
    rz = (R[1,0]-R[0,1])/denom
    return list(theta * np.array([rx, ry, rz]))


def axis_angle_to_rpy(r):
    R = _axis_angle_to_matrix(r)
    roll, pitch, yaw = _matrix_to_rpy_zyx(R)
    if roll < 0: roll += 2*np.pi
    if pitch < 0: pitch += 2*np.pi
    if yaw < 0: yaw += 2*np.pi
    return [roll, pitch, yaw]


def rpy_to_axis_angle(rpy):
    R = _rpy_zyx_to_matrix(rpy[0], rpy[1], rpy[2])
    return _matrix_to_axis_angle(R)


class RuckigInterpolator:
    def __init__(self, control_period=0.008,
                 max_velocity=None, max_acceleration=None, max_jerk=None):
        import ruckig
        self._ruckig_mod = ruckig
        self.dof = 6
        self.dt = float(control_period)
        self._otg = ruckig.Ruckig(self.dof, self.dt)
        self._inp = ruckig.InputParameter(self.dof)
        self._out = ruckig.OutputParameter(self.dof)

        if max_velocity is None:
            max_velocity = [0.5]*6
        if max_acceleration is None:
            max_acceleration = [5.0]*6
        if max_jerk is None:
            max_jerk = [5.0]*6
        self._inp.max_velocity = [float(v) for v in max_velocity]
        self._inp.max_acceleration = [float(v) for v in max_acceleration]
        self._inp.max_jerk = [float(v) for v in max_jerk]

        self._inp.current_position = [0.0]*6
        self._inp.current_velocity = [0.0]*6
        self._inp.current_acceleration = [0.0]*6
        self._inp.target_position = [0.0]*6
        self._inp.target_velocity = [0.0]*6
        self._inp.target_acceleration = [0.0]*6

        self._init = False

    @property
    def initialized(self):
        return self._init

    def set_initial(self, pose_aa):
        rpy = axis_angle_to_rpy(pose_aa[3:])
        pos = list(pose_aa[:3]) + rpy
        self._inp.current_position = pos
        self._inp.target_position = pos
        self._init = True

    def set_target(self, pose_aa):
        rpy = axis_angle_to_rpy(pose_aa[3:])
        for i in range(3):
            diff = rpy[i] - self._inp.current_position[i+3]
            if diff > np.pi:
                rpy[i] -= 2.0 * np.pi
            elif diff < -np.pi:
                rpy[i] += 2.0 * np.pi
        self._inp.target_position = list(pose_aa[:3]) + rpy

    def step(self):
        if not self._init:
            return None
        res = self._otg.update(self._inp, self._out)
        result = self._ruckig_mod.Result
        if res == result.Error:
            return None
        
        # Whether Working or Finished, we update current state to the output of Ruckig
        # so that we maintain the exact continuous position.
        new_pos = list(self._out.new_position)
        self._inp.current_position = new_pos
        self._inp.current_velocity = list(self._out.new_velocity)
        self._inp.current_acceleration = list(self._out.new_acceleration)

        aa = rpy_to_axis_angle(new_pos[3:])
        return new_pos[:3] + aa
