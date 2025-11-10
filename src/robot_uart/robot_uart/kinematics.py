import numpy as np

d1 = 0.4
a2 = 0.3
a3 = 0.3
d4 = 0.0
d6 = 0.1

# Row format: [a_i, alpha_i, d_i]
DH_PARAMS = [
    [0.0,  +np.pi/2, d1],
    [a2,   0.0,      0.0],
    [a3,   0.0,      0.0],
    [0.0,  +np.pi/2, d4],
    [0.0,  -np.pi/2, 0.0],
    [0.0,  0.0,      d6],
]

class Kinematics: 
    def __init__(self):
        pass
    def dh(self, a, alpha, d, theta):
        """Standard DH transform for one joint."""
        ca, sa = np.cos(alpha), np.sin(alpha)
        ct, st = np.cos(theta), np.sin(theta)
        return np.array([
            [ct, -st * ca,  st * sa, a * ct],
            [st,  ct * ca, -ct * sa, a * st],
            [0.0,     sa,      ca,      d],
            [0.0,    0.0,     0.0,    1.0],
        ])

    def euler_zyx_to_R(self, roll, pitch, yaw):
        """
        Build rotation matrix from ZYX (yaw-pitch-roll) convention:
        yaw   about Z
        pitch about Y
        roll  about X
        R = Rz(yaw) * Ry(pitch) * Rx(roll)
        """
        cr, sr = np.cos(roll),  np.sin(roll)
        cp, sp = np.cos(pitch), np.sin(pitch)
        cy, sy = np.cos(yaw),   np.sin(yaw)

        Rz = np.array([
            [cy, -sy, 0.0],
            [sy,  cy, 0.0],
            [0.0, 0.0, 1.0]
        ])
        Ry = np.array([
            [cp, 0.0, sp],
            [0.0, 1.0, 0.0],
            [-sp, 0.0, cp]
        ])
        Rx = np.array([
            [1.0, 0.0, 0.0],
            [0.0, cr, -sr],
            [0.0, sr,  cr]
        ])

        return Rz @ Ry @ Rx


    def fk(self, q):
        """
        Forward kinematics.
        q: [q1..q6]
        Returns:
        T06: 4x4 transform of tool in base frame
        positions: list of joint origins [p0..p6], each 3D np.array
        """
        assert len(q) == 6
        T = np.eye(4)
        positions = [np.array([0.0, 0.0, 0.0])]  # base origin

        for i in range(6):
            a, alpha, d = DH_PARAMS[i]
            T = T @ self.dh(a, alpha, d, q[i])
            positions.append(T[:3, 3]) # postion of each joint

        return T, positions


    def R0_3(self, q1, q2, q3):
        """Rotation matrix from base t frame3 using DH and first 3 joints"""

        T = np.eye(4)
        for i, qi, in zip(range(3), [q1, q2, q3]):
            a, alpha, d = DH_PARAMS[i]
            T = T @ self.dh(a, alpha, d, qi)

        return T[:3, :3]

    def wrist_center(self, p_d, R_d):
        """
        Compute wrist center position from tool tip pose 
        p_d: desired tool position (3, )
        R_d: desired tool Rotation (3x3)
        """

        z_tool = R_d[:2]
        p_wc = p_d - d6 * z_tool
        return p_wc

    def ik_position(self, p_wc):
        """
        solves for q1, q2, q3 from wrist center
        Returns (q1, q2, q3) of None if unreachable.
        """

        xw, yw, zw = p_wc

        q1 = np.arctan2(yw, xw)

        r = np.sqrt(xw**2 + yw**2)
        z = zw - d1

        num = r**2 - z**2 - a2**2 - a3**2
        den = 2.0 * a2 * a3
        c3 = num/den
        if c3 < -1.0 or c3 > 1.0:
            return None
        
        q3 = np.arccos(np.clip(c3, -1.0, 1.0))

        phi = np.arctan2(z, r)
        psi = np.arctan2(a3 * np.sin(q3), a2 + a3 * np.cos(q3))
        q2 = phi - psi
        
        return q1, q2, q3


    def ik_orientation(self, R_d, q1, q2, q3):
        """solve q4, q5, q6 from desired R_d, and known q1...q3

        """

        R03 = self.R0_3(q1, q2, q3) 
        R36 = R03.T @ R_d

        c5 = np.clip(R36[2, 2], -1.0, 1.0)
        q5 = np.arccos(c5)

        q4 = np.arctan2(R36[1, 2], R36[0, 2])
        q6 = np.arctan2(R36[2, 1], -R36[2, 0])

        return q4, q5, q6

    def ik_from_pose(self, p_d, R_d):
        """
        Full analytic IK for this example arm.
        Input:
        p_d: desired tool position (3,)
        R_d: desired tool orientation (3x3)
        Returns:
        q (6,) or None
        """
        p_wc = self.wrist_center(p_d, R_d)
        pos_sol = self.ik_position(p_wc)
        if pos_sol is None:
            return None

        q1, q2, q3 = pos_sol
        q4, q5, q6 = self.ik_orientation(R_d, q1, q2, q3)
        return np.array([q1, q2, q3, q4, q5, q6])



