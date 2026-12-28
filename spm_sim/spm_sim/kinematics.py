"""canonical kinematics for the spm, adapted from firmware kinematics

conventions:
each function works on so(3) (rotation matrices) coordinate free
origin at the remote center of rotation (o) with z up and gravity -z
support spatial and body angular velocities

"""

from __future__ import annotations
 
from dataclasses import dataclass
 
import numpy as np
 
ZHAT = np.array([0.0, 0.0, 1.0])
ETA = 2.0 * np.pi * np.arange(3) / 3.0
 
 
# -------------> so(3) utilities
 
# hat map
def hat(x) -> np.ndarray:
    return np.array([[0.0, -x[2], x[1]],
                     [x[2], 0.0, -x[0]],
                     [-x[1], x[0], 0.0]])
 

# exp map
def exp_so3(phi) -> np.ndarray:
    phi = np.asarray(phi, dtype=float)
    th = np.linalg.norm(phi)
    K = hat(phi)
    if th < 1e-8:
        return np.eye(3) + K + 0.5 * K @ K
    return np.eye(3) + np.sin(th) / th * K + (1 - np.cos(th)) / th ** 2 * K @ K
 

def log_so3(R) -> np.ndarray:
    """inverse of exp_so3 (rotation vector), valid for angles < pi"""
    c = np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0)
    th = np.arccos(c)
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if th < 1e-8:
        return 0.5 * v
    return th / (2.0 * np.sin(th)) * v
 
 
def geodesic_angle(R1, R2) -> float:
    """error metric, e_R = arccos((tr(R1ᵀR2) - 1)/2) rad"""
    M = np.asarray(R1).T @ np.asarray(R2)
    s = 0.5 * np.linalg.norm([M[2, 1] - M[1, 2], M[0, 2] - M[2, 0], M[1, 0] - M[0, 1]])
    return float(np.arctan2(s, (np.trace(M) - 1.0) / 2.0))
 
 
def Rx(a): return exp_so3([a, 0.0, 0.0])
def Ry(a): return exp_so3([0.0, a, 0.0])
def Rz(a): return exp_so3([0.0, 0.0, a])
 
 
def R_from_firmware_rpy(roll, pitch, yaw) -> np.ndarray:
    """should be avoided at all costs (legacy); R = Rx(yaw) dot Ry(pitch) dot Rz(roll)"""
    return Rx(yaw) @ Ry(pitch) @ Rz(roll)
 
 
def tilt_angle(R) -> float:
    """angle between platform axis and z axis """
    return float(np.arccos(np.clip(R[2, 2], -1.0, 1.0)))
 
 
def wrap(a):
    """wrap to [-pi, pi), used for branch tracking esp with arctan2"""
    return (np.asarray(a) + np.pi) % (2.0 * np.pi) - np.pi
 
 
# -------------------> spm kinematics
 
# safety margins for type 1 and 2 singularities and inverse condition number of Jx
@dataclass
class Margins:
    type1: np.ndarray
    det_Jx: float
    inv_condition: float
 
    @property
    def type1_min(self) -> float:
        return float(np.min(self.type1))
 
 
class SPMKinematics:
    """constructed inverse/forward kinematics for the spm from config/hardware/[version]"""
 
    def __init__(self, alpha1, alpha2=None, beta=None, working_mode=None):
        if alpha2 is None:   # params object
            kp = getattr(alpha1, "kinematics", alpha1)
            alpha1, alpha2, beta = kp.alpha1, kp.alpha2, kp.beta
        self.alpha1, self.alpha2, self.beta = float(alpha1), float(alpha2), float(beta)
        self.sa1, self.ca1 = np.sin(self.alpha1), np.cos(self.alpha1)
        self.ca2 = np.cos(self.alpha2)
        sb, cb = np.sin(self.beta), np.cos(self.beta)
        self.v_home = np.stack([np.cos(ETA) * sb, np.sin(ETA) * sb, -cb * np.ones(3)], axis=1)  # rows
 
        if working_mode is None:
            working_mode = self._legacy_home_mode()
        self.working_mode = np.asarray(working_mode, dtype=float).reshape(3)
        self.home_angles = self.ik(np.eye(3))
        if self.home_angles is None:
            raise ValueError("geometry has no IK solution at R = I")
 


    def v(self, R) -> np.ndarray:
        """platform joint axes v_i = R v_i,home (rows)"""
        return self.v_home @ np.asarray(R).T
 
    def w(self, theta) -> np.ndarray:
        """intermediate joint axes w_i(theta_i) (rows)"""
        phi = ETA - np.asarray(theta, dtype=float)
        return np.stack([np.cos(phi) * self.sa1, np.sin(phi) * self.sa1, -self.ca1 * np.ones(3)], axis=1)
 
    def leg_coeffs(self, R):
        """get A,B,C coefficents for each leg"""
        v = self.v(R)
        ce, se = np.cos(ETA), np.sin(ETA)
        A = self.sa1 * (ce * v[:, 0] + se * v[:, 1])
        B = self.sa1 * (se * v[:, 0] - ce * v[:, 1])
        C = self.ca2 + self.ca1 * v[:, 2]
        return A, B, C
 
    def _legacy_home_mode(self):
        A, B, C = self.leg_coeffs(np.eye(3))
        disc = 4 * (A ** 2 + B ** 2 - C ** 2)
        t1 = (2 * B + np.sqrt(disc)) / (2 * (C + A))
        theta = 2 * np.arctan(t1)
        return np.sign(self.c(np.eye(3), theta))
 
    # INVERSE KINEMATICS
    def ik_roots(self, R):
        """compute both ik roots, angles in [-pi, pi). we have branch tracking to pick correct root later (in ik)"""
        A, B, C = self.leg_coeffs(R)
        K = np.hypot(A, B)
        valid = K > np.abs(C)
        gamma = np.arctan2(B, A)
        delta = np.arccos(np.clip(C / np.where(K > 0, K, 1.0), -1.0, 1.0))
        return wrap(gamma + delta), wrap(gamma - delta), valid
 
    def ik(self, R, prev=None):
        """joint angles for orientation R
        prev: previous joint angles for branch tracking, should be used though not necessary
        """
        tp, tm, valid = self.ik_roots(R)
        if not np.all(valid):
            return None
        theta = np.where(self.working_mode > 0, tp, tm)
        if prev is not None:
            prev = np.asarray(prev, dtype=float)
            theta = prev + wrap(theta - prev)
        return theta
 
    # FORWARD KINEMATICS
    def constraint(self, R, theta) -> np.ndarray:
        """loop-closure residual"""
        return np.einsum("ij,ij->i", self.w(theta), self.v(R)) - self.ca2
 
    def fk(self, theta, R0=None, tol=1e-13, max_iter=50):
        """Newton on SO(3): R ← exp(δ̂) R with Jx δ = -f.
 
        (∂f_i/∂δ = (v_i × w_i)ᵀ, i.e. the FK Newton Jacobian *is* Jx, so FK
        fails exactly at Type II singularities.) Converges to the assembly mode
        nearest R0 (default: identity / home). Returns None on failure.

        40% no clue whats going on here
        """
        R = np.eye(3) if R0 is None else np.array(R0, dtype=float)
        w = self.w(theta)
        for _ in range(max_iter):
            v = self.v(R)
            f = np.einsum("ij,ij->i", w, v) - self.ca2
            if np.max(np.abs(f)) < tol:
                return R
            Jx = np.cross(v, w)
            try:
                d = -np.linalg.solve(Jx, f)
            except np.linalg.LinAlgError:
                return None
            R = exp_so3(d) @ R
        return R if np.max(np.abs(self.constraint(R, theta))) < 1e3 * tol else None
 
    # DIFFERENTIAL KINEMATICS
    def c(self, R, theta) -> np.ndarray:
        """c_i = (z x w_i) dot v_i"""
        return np.einsum("ij,ij->i", np.cross(ZHAT, self.w(theta)), self.v(R))
 
    def jacobians(self, R, theta):
        """(Jx, c) with Jx omega = diag(c) theta' (omega spatial)."""
        v, w = self.v(R), self.w(theta)
        return np.cross(v, w), np.einsum("ij,ij->i", np.cross(ZHAT, w), v)
 
    def J_forward(self, R, theta) -> np.ndarray:
        Jx, c = self.jacobians(R, theta)
        return np.linalg.solve(Jx, np.diag(c))
 
    def J_inverse(self, R, theta) -> np.ndarray:
        Jx, c = self.jacobians(R, theta)
        return Jx / c[:, None]
 
    def joint_rates(self, R, theta, omega, body_frame=False):
        """theta' for a desired angular velocity (spatial, or body if body_frame)"""
        omega = np.asarray(omega, dtype=float)
        if body_frame:
            omega = np.asarray(R) @ omega
        return self.J_inverse(R, theta) @ omega
 
    # SINGULARITY MARGINS
    def margins(self, R, theta=None) -> Margins:
        A, B, C = self.leg_coeffs(R)
        K2 = A ** 2 + B ** 2
        type1 = np.where(K2 > 1e-12, (K2 - C ** 2) / np.where(K2 > 1e-12, K2, 1.0), 0.0)
        if theta is None:
            theta = self.ik(R)
        if theta is None:
            return Margins(type1, np.nan, np.nan)
        Jx, c = self.jacobians(R, theta)
        s = np.linalg.svd(np.linalg.solve(Jx, np.diag(c)), compute_uv=False) \
            if abs(np.linalg.det(Jx)) > 1e-14 else np.array([1.0, 0.0])
        return Margins(type1, float(np.linalg.det(Jx)), float(s[-1] / s[0]))
 
 
# ------------------> sip kinematics
 
def pivot_position(R, h) -> np.ndarray:
    """pivot at the platform center: p = -h R z (bottom hemisphere)"""
    return -h * np.asarray(R)[:, 2]
 
 
def pivot_kinematics(R, omega, alpha, h):
    """(p, p', p") of the pivot for spatial angular velocity/acceleration"""
    p = pivot_position(R, h)
    omega, alpha = np.asarray(omega, float), np.asarray(alpha, float)
    pd = np.cross(omega, p)
    pdd = np.cross(alpha, p) + np.cross(omega, pd)
    return p, pd, pdd