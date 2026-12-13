"""Audited 6-DOF robot kinematics (Standard DH), SE(3) frame isolation, and time-series IK/FK verification.

Implements LỆNH 03, LỆNH 05, LỆNH 06, and cached-DH optimization (LỆNH 09) without modifying
or importing E:\\datn at runtime. Hardware control is strictly excluded.
"""
from __future__ import annotations

import hashlib
import json
import math
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

TWO_PI = 2.0 * math.pi
VALID_B0_STATUSES = {
    "DIRECT_MULTI_MARKER",
    "DIRECT_SINGLE_MARKER",
    "OPTICAL_FLOW_PNP",
    "DERIVED_CURVE_EXACT_KNOT_SOURCE_TIME",
    "DERIVED_CURVE_SMOOTHED_SOURCE_TIME",
    "DERIVED_CURVE_INTERPOLATED_NOT_MEASURED",
}

# Explicit mathematical thresholds (frozen by design, documented in KINEMATICS_SOURCE_AUDIT.md):
WRIST_SINGULAR_S5_TOL = 1e-4       # |sin(q5)| < 1e-4 (~0.0057 deg): exact wrist lock singularity -> IK_SINGULAR
WRIST_NEAR_SING_S5_TOL = 1e-2      # |sin(q5)| < 1e-2 (~0.573 deg): near-singular warning flag
SHOULDER_SING_H_TOL_MM = 1e-3      # sqrt(xc^2+yc^2) - |e_vai| < 1e-3 mm -> IK_SINGULAR
SO3_ORTHO_TOL = 1e-4               # max|R^T R - I| and |det(R)-1| for valid rotation input
FK_POS_VERIFY_TOL_MM = 1e-2        # FK vs Target position verification threshold (0.01 mm)
FK_ROT_VERIFY_TOL_DEG = 1e-2       # FK vs Target geodesic rotation threshold (0.01 deg)
DEFAULT_BRANCH_JUMP_DEG = 35.0     # max single-step joint change within a continuous segment before flagging jump
SOLVER_ALGORITHM_VERSION = "dp_timeaware_v2"
SOLVER_CAUSALITY = "OFFLINE_FULL_SEGMENT_DP_USES_FUTURE"


def kinematics_code_fingerprint() -> str:
    """Return short SHA-256 of this module so cache keys invalidate automatically on algorithm changes."""
    return hashlib.sha256(Path(__file__).read_bytes()).hexdigest()[:16]


def wrap_pi(angle_rad: float) -> float:
    """Wrap angle into (-pi, pi]."""
    y = float(angle_rad) - TWO_PI * math.floor((float(angle_rad) + math.pi) / TWO_PI)
    return y + TWO_PI if y <= -math.pi else y


def project_so3(R: np.ndarray) -> np.ndarray:
    U, _, Vt = np.linalg.svd(np.asarray(R, dtype=np.float64))
    Rm = U @ Vt
    if np.linalg.det(Rm) < 0.0:
        U[:, -1] *= -1.0
        Rm = U @ Vt
    return Rm


def validate_so3(R: np.ndarray, tol: float = SO3_ORTHO_TOL) -> Tuple[bool, str]:
    Rm = np.asarray(R, dtype=np.float64)
    if Rm.shape != (3, 3) or not np.isfinite(Rm).all():
        return False, "NON_FINITE_OR_BAD_SHAPE_ROTATION"
    ortho = float(np.max(np.abs(Rm.T @ Rm - np.eye(3))))
    det_err = abs(float(np.linalg.det(Rm)) - 1.0)
    if ortho > tol or det_err > tol:
        return False, f"INVALID_SO3(ortho={ortho:.2e},det_err={det_err:.2e})"
    return True, ""


def geodesic_angle_deg(R1: np.ndarray, R2: np.ndarray) -> float:
    tr = float(np.trace(np.asarray(R1, dtype=np.float64).T @ np.asarray(R2, dtype=np.float64)))
    return float(math.degrees(math.acos(max(-1.0, min(1.0, 0.5 * (tr - 1.0))))))


def rpy_deg_to_R(roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    """Fixed-XYZ / intrinsic-ZYX convention: R = Rz(Yaw) @ Ry(Pitch) @ Rx(Roll)."""
    rx, ry, rz = math.radians(roll_deg), math.radians(pitch_deg), math.radians(yaw_deg)
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    return np.array([
        [cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx],
        [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx],
        [-sy,     cy * sx,                cy * cx],
    ], dtype=np.float64)


def R_to_rpy_deg(R: np.ndarray) -> Tuple[float, float, float]:
    """Invert R = Rz(Yaw) @ Ry(Pitch) @ Rx(Roll) -> (Roll_deg, Pitch_deg, Yaw_deg)."""
    Rm = np.asarray(R, dtype=np.float64)
    c_p = math.hypot(Rm[0, 0], Rm[1, 0])
    pitch = math.atan2(-Rm[2, 0], c_p)
    if c_p < 1e-9:
        roll = 0.0
        yaw = math.atan2(-Rm[0, 1], Rm[1, 1])
    else:
        roll = math.atan2(Rm[2, 1], Rm[2, 2])
        yaw = math.atan2(Rm[1, 0], Rm[0, 0])
    # Stabilize exact -180 vs +180 wrap noise cleanly
    r_deg, p_deg, y_deg = math.degrees(roll), math.degrees(pitch), math.degrees(yaw)
    if abs(r_deg + 180.0) < 1e-7:
        r_deg = 180.0
    if abs(y_deg + 180.0) < 1e-7:
        y_deg = 180.0
    return r_deg, p_deg, y_deg


def quat_to_R(q: Sequence[float]) -> np.ndarray:
    """Convert unit quaternion [qx, qy, qz, qw] to 3x3 rotation matrix."""
    arr = np.asarray(q, dtype=np.float64).reshape(4)
    nrm = float(np.linalg.norm(arr))
    if not math.isfinite(nrm) or nrm < 1e-12:
        raise ValueError("Invalid zero/non-finite quaternion")
    qx, qy, qz, qw = [float(v / nrm) for v in arr]
    return np.array([
        [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw),       2.0 * (qx * qz + qy * qw)],
        [2.0 * (qx * qy + qz * qw),       1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qx * qw)],
        [2.0 * (qx * qz - qy * qw),       2.0 * (qy * qz + qx * qw),       1.0 - 2.0 * (qx * qx + qy * qy)],
    ], dtype=np.float64)


def R_to_quat(R: np.ndarray, ref_q: Optional[Sequence[float]] = None) -> np.ndarray:
    """Convert 3x3 rotation matrix to unit quaternion [qx, qy, qz, qw] (Shepperd's method)."""
    Rm = np.asarray(R, dtype=np.float64)
    # Fast-path orthogonal matrices (avoid per-frame LAPACK SVD when already SO(3))
    if float(np.max(np.abs(Rm.T @ Rm - np.eye(3)))) > 1e-6:
        Rm = project_so3(Rm)
    tr = float(np.trace(Rm))
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        qw = 0.25 * s
        qx = (Rm[2, 1] - Rm[1, 2]) / s
        qy = (Rm[0, 2] - Rm[2, 0]) / s
        qz = (Rm[1, 0] - Rm[0, 1]) / s
    elif Rm[0, 0] > Rm[1, 1] and Rm[0, 0] > Rm[2, 2]:
        s = math.sqrt(max(1e-12, 1.0 + Rm[0, 0] - Rm[1, 1] - Rm[2, 2])) * 2.0
        qw = (Rm[2, 1] - Rm[1, 2]) / s
        qx = 0.25 * s
        qy = (Rm[0, 1] + Rm[1, 0]) / s
        qz = (Rm[0, 2] + Rm[2, 0]) / s
    elif Rm[1, 1] > Rm[2, 2]:
        s = math.sqrt(max(1e-12, 1.0 + Rm[1, 1] - Rm[0, 0] - Rm[2, 2])) * 2.0
        qw = (Rm[0, 2] - Rm[2, 0]) / s
        qx = (Rm[0, 1] + Rm[1, 0]) / s
        qy = 0.25 * s
        qz = (Rm[1, 2] + Rm[2, 1]) / s
    else:
        s = math.sqrt(max(1e-12, 1.0 + Rm[2, 2] - Rm[0, 0] - Rm[1, 1])) * 2.0
        qw = (Rm[1, 0] - Rm[0, 1]) / s
        qx = (Rm[0, 2] + Rm[2, 0]) / s
        qy = (Rm[1, 2] + Rm[2, 1]) / s
        qz = 0.25 * s
    q = np.array([qx, qy, qz, qw], dtype=np.float64)
    q /= max(float(np.linalg.norm(q)), 1e-12)
    if ref_q is not None:
        rq = np.asarray(ref_q, dtype=np.float64).reshape(4)
        if np.isfinite(rq).all() and float(np.dot(q, rq)) < 0.0:
            q = -q
    elif qw < 0.0:
        q = -q
    return q


def se3_from_rpy_xyz(xyz_mm: Sequence[float], rpy_deg: Sequence[float]) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = rpy_deg_to_R(float(rpy_deg[0]), float(rpy_deg[1]), float(rpy_deg[2]))
    T[:3, 3] = np.asarray(xyz_mm, dtype=np.float64).reshape(3)
    return T


def se3_from_quat_xyz(xyz_mm: Sequence[float], q: Sequence[float]) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = quat_to_R(q)
    T[:3, 3] = np.asarray(xyz_mm, dtype=np.float64).reshape(3)
    return T


def invert_se3(T: np.ndarray) -> np.ndarray:
    Rm = np.asarray(T[:3, :3], dtype=np.float64)
    p = np.asarray(T[:3, 3], dtype=np.float64)
    inv = np.eye(4, dtype=np.float64)
    inv[:3, :3] = Rm.T
    inv[:3, 3] = -Rm.T @ p
    return inv


def transform_B0_to_robot_F(T_R_B0: np.ndarray, T_B0_B: np.ndarray, T_F_B: np.ndarray) -> np.ndarray:
    """Explicit LỆNH 03 coordinate chain: T_R_F(t) = T_R_B0 @ T_B0_B(t) @ inv(T_F_B)."""
    return np.asarray(T_R_B0, dtype=np.float64) @ np.asarray(T_B0_B, dtype=np.float64) @ invert_se3(T_F_B)


@dataclass(frozen=True)
class RobotSpec:
    profile_id: str
    label: str
    a_mm: Tuple[float, ...]
    d_mm: Tuple[float, ...]
    alpha_deg: Tuple[float, ...]
    q_min_deg: Tuple[float, ...]
    q_max_deg: Tuple[float, ...]
    q_home_deg: Tuple[float, ...]
    dh_convention: str
    end_effector_frame_F: str
    source_sha256: str


def load_robot_specs(config_path: Path) -> Tuple[str, Dict[str, RobotSpec]]:
    data = json.loads(Path(config_path).read_text("utf-8"))
    out: Dict[str, RobotSpec] = {}
    for pid, item in data["profiles"].items():
        out[pid] = RobotSpec(
            profile_id=pid,
            label=str(item["label"]),
            a_mm=tuple(float(x) for x in item["a_mm"]),
            d_mm=tuple(float(x) for x in item["d_mm"]),
            alpha_deg=tuple(float(x) for x in item["alpha_deg"]),
            q_min_deg=tuple(float(x) for x in item["q_min_deg"]),
            q_max_deg=tuple(float(x) for x in item["q_max_deg"]),
            q_home_deg=tuple(float(x) for x in item["q_home_deg"]),
            dh_convention=str(item.get("dh_convention", "")),
            end_effector_frame_F=str(item.get("end_effector_frame_F", "")),
            source_sha256=str(item.get("source_sha256", "")),
        )
    return str(data.get("default_profile", "DATN_VENV_DEFAULT")), out


def load_default_placement(config_path: Path) -> Dict[str, Any]:
    return json.loads(Path(config_path).read_text("utf-8"))


class RobotModel:
    """Cached Standard-DH 6-DOF manipulator model with spherical wrist analytic IK & FK."""

    def __init__(self, spec: RobotSpec) -> None:
        self.spec = spec
        if len(spec.a_mm) != 6 or len(spec.d_mm) != 6 or len(spec.alpha_deg) != 6:
            raise ValueError("DH tables must have 6 joints")
        if tuple(spec.alpha_deg) != (90.0, 0.0, 90.0, -90.0, 90.0, 0.0) or any(spec.a_mm[i] != 0.0 for i in (2, 3, 4, 5)) or spec.d_mm[4] != 0.0:
            raise ValueError("Analytic spherical-wrist IK requires alpha=(90,0,90,-90,90,0), a3..a6=0, d5=0")
        self.a = list(spec.a_mm)
        self.d = list(spec.d_mm)
        self.alpha_rad = [math.radians(x) for x in spec.alpha_deg]
        self.ca = [math.cos(al) for al in self.alpha_rad]
        self.sa = [math.sin(al) for al in self.alpha_rad]
        self.q_min_rad = [math.radians(x) for x in spec.q_min_deg]
        self.q_max_rad = [math.radians(x) for x in spec.q_max_deg]
        self.q_home_rad = [math.radians(x) for x in spec.q_home_deg]

        # Physical joint periodicity: ONLY joints whose mechanical range exceeds 360 deg allow +-2pi wrap across +-180!
        self.is_periodic = [(hi - lo) > (360.0 + 1e-6) for lo, hi in zip(spec.q_min_deg, spec.q_max_deg)]

        # Precomputed geometric invariants (LỆNH 09 optimization)
        self.e_vai = float(self.d[1] + self.d[2])
        self.L3 = float(math.hypot(self.a[2], self.d[3]))
        self.phi = float(math.atan2(self.d[3], self.a[2]))
        self.config_hash = hashlib.sha256(json.dumps({
            "a": self.a, "d": self.d, "alpha": spec.alpha_deg,
            "q_min": spec.q_min_deg, "q_max": spec.q_max_deg,
        }, sort_keys=True).encode("utf-8")).hexdigest()[:16]

    def fk_all(self, q_rad: Sequence[float]) -> np.ndarray:
        """Compute (7, 4, 4) frames T_0^0 .. T_0^6 using precomputed cos/sin(alpha)."""
        F = np.empty((7, 4, 4), dtype=np.float64)
        F[0] = np.eye(4, dtype=np.float64)
        for i in range(6):
            qi = float(q_rad[i])
            c, s = math.cos(qi), math.sin(qi)
            ca, sa = self.ca[i], self.sa[i]
            Ai = np.array([
                [c,  -s * ca,  s * sa, self.a[i] * c],
                [s,   c * ca, -c * sa, self.a[i] * s],
                [0.0, sa,      ca,     self.d[i]],
                [0.0, 0.0,     0.0,    1.0],
            ], dtype=np.float64)
            F[i + 1] = F[i] @ Ai
        return F

    def fk_batch(self, Q_rad: np.ndarray) -> np.ndarray:
        """Vectorized FK for (N, 6) rad -> (N, 4, 4) T_0^6 matrices."""
        Q = np.atleast_2d(np.asarray(Q_rad, dtype=np.float64))
        n = len(Q)
        T = np.broadcast_to(np.eye(4, dtype=np.float64), (n, 4, 4)).copy()
        Ai = np.zeros((n, 4, 4), dtype=np.float64)
        Ai[:, 3, 3] = 1.0
        for i in range(6):
            c = np.cos(Q[:, i])
            s = np.sin(Q[:, i])
            ca, sa = self.ca[i], self.sa[i]
            Ai[:, 0, 0], Ai[:, 0, 1], Ai[:, 0, 2], Ai[:, 0, 3] = c, -s * ca, s * sa, self.a[i] * c
            Ai[:, 1, 0], Ai[:, 1, 1], Ai[:, 1, 2], Ai[:, 1, 3] = s, c * ca, -c * sa, self.a[i] * s
            Ai[:, 2, 1], Ai[:, 2, 2], Ai[:, 2, 3] = sa, ca, self.d[i]
            T = T @ Ai
        return T

    def link_points_for_draw(self, q_rad: Sequence[float]) -> Tuple[np.ndarray, np.ndarray]:
        """Return polyline (13, 3) link vertices and (7, 4, 4) joint frames for 3D visualization."""
        F = self.fk_all(q_rad)
        pts = [F[0, :3, 3]]
        for i in range(1, 7):
            pts.append(F[i - 1, :3, 3] + self.d[i - 1] * F[i - 1, :3, 2])
            pts.append(F[i, :3, 3])
        return np.asarray(pts, dtype=np.float64), F

    def joint_distance(self, q_a: Sequence[float], q_b: Sequence[float]) -> Tuple[float, float]:
        """Compute L2 and max-axis distance respecting actual joint periodicity (no false +-360 wraps)."""
        sq = 0.0
        mx = 0.0
        for j in range(6):
            d = abs(float(q_a[j]) - float(q_b[j]))
            sq += d * d
            if d > mx:
                mx = d
        return math.sqrt(sq), mx

    def _fit_joint_variants(self, angle_wrapped: float, joint_idx: int) -> List[float]:
        """Return valid in-limit values for joint_idx without wrapping across mechanical hard-stops."""
        lo, hi = self.q_min_rad[joint_idx], self.q_max_rad[joint_idx]
        tol = 1e-9
        if self.is_periodic[joint_idx]:
            vals = []
            for k in (-1, 0, 1):
                v = angle_wrapped + k * TWO_PI
                if lo - tol <= v <= hi + tol:
                    vals.append(max(lo, min(hi, v)))
            return vals
        # Non-periodic joints: only raw wrapped (-pi, pi] inside [lo, hi] (or exact +-pi edge if limit is +-pi)
        vals = []
        if lo - tol <= angle_wrapped <= hi + tol:
            vals.append(max(lo, min(hi, angle_wrapped)))
        # Handle exact boundary q=-pi when limit includes -pi (e.g., joint 4 [-180, 180])
        if abs(angle_wrapped - math.pi) < 1e-7 and lo - tol <= -math.pi <= hi + tol:
            vals.append(-math.pi)
        return vals

    def ik_candidates(
        self,
        T_R_F: np.ndarray,
        q_ref_rad: Optional[Sequence[float]] = None,
        wrist_sing_tol: float = WRIST_SINGULAR_S5_TOL,
        shoulder_sing_tol: float = SHOULDER_SING_H_TOL_MM,
    ) -> Dict[str, Any]:
        """Compute all analytical IK branches for 4x4 SE(3) target T_R_F.

        Returns dict with:
            status: 'IK_OK' | 'IK_UNREACHABLE' | 'IK_SINGULAR' | 'IK_LIMIT_VIOLATION' | 'IK_INVALID_INPUT'
            candidates: list of {'q': np.ndarray(6), 'branch': (sg, el, sw), 'near_singular': bool, 's5': float}
            reason: human-readable reason string
            near_singular: bool
        """
        Tm = np.asarray(T_R_F, dtype=np.float64)
        if Tm.shape != (4, 4) or not np.isfinite(Tm).all():
            return {"status": "IK_INVALID_INPUT", "candidates": [], "reason": "T_R_F non-finite or bad shape", "near_singular": False}
        ok_rot, rot_err = validate_so3(Tm[:3, :3])
        if not ok_rot:
            return {"status": "IK_INVALID_INPUT", "candidates": [], "reason": rot_err, "near_singular": False}

        R = Tm[:3, :3]
        p = Tm[:3, 3]
        q_ref = list(q_ref_rad) if q_ref_rad is not None else list(self.q_home_rad)

        a1, a2, d1, d6 = self.a[0], self.a[1], self.d[0], self.d[5]
        xc = float(p[0] - d6 * R[0, 2])
        yc = float(p[1] - d6 * R[1, 2])
        zc = float(p[2] - d6 * R[2, 2])
        rho2 = xc * xc + yc * yc
        h2 = rho2 - self.e_vai * self.e_vai
        if h2 < -1e-9:
            return {"status": "IK_UNREACHABLE", "candidates": [], "reason": "Mục tiêu nằm trong vùng cấm trục 1 (rho < e_vai)", "near_singular": False}
        h = math.sqrt(max(h2, 0.0))

        # Check shoulder singularity explicitly when workspace radius touches |e_vai|
        if h < shoulder_sing_tol:
            # Determine if elbow is even reachable at shoulder singularity before labeling
            return {"status": "IK_SINGULAR", "candidates": [], "reason": f"Kỳ dị vai: tâm cổ tay trên trục khớp 1 (h={h:.2e} mm)", "near_singular": True}

        reachable_branches = 0
        limit_rejected = 0
        singular_rejected = 0
        near_sing_any = False
        valid_cands: List[Dict[str, Any]] = []

        R_l = R.tolist()
        for sg in (1.0, -1.0):
            c1 = (xc * sg * h - yc * self.e_vai) / rho2
            s1 = (yc * sg * h + xc * self.e_vai) / rho2
            th1 = wrap_pi(math.atan2(s1, c1))
            u = xc * c1 + yc * s1 - a1
            v = zc - d1
            cb = (u * u + v * v - a2 * a2 - self.L3 * self.L3) / (2.0 * a2 * self.L3)
            if abs(cb) > 1.0 + 1e-9:
                continue
            cb_clamped = max(-1.0, min(1.0, cb))
            sb_mag = math.sqrt(max(0.0, 1.0 - cb_clamped * cb_clamped))

            for el_sign in (1.0, -1.0):
                sb = el_sign * sb_mag
                th3 = wrap_pi(math.atan2(sb, cb_clamped) + self.phi)
                K = a2 + self.L3 * cb_clamped
                Ls = self.L3 * sb
                th2 = wrap_pi(math.atan2(v * K - u * Ls, u * K + v * Ls))
                c23 = math.cos(th2 + th3)
                s23 = math.sin(th2 + th3)

                r11 = c1 * c23 * R_l[0][0] + s1 * c23 * R_l[1][0] + s23 * R_l[2][0]
                r12 = c1 * c23 * R_l[0][1] + s1 * c23 * R_l[1][1] + s23 * R_l[2][1]
                r13 = c1 * c23 * R_l[0][2] + s1 * c23 * R_l[1][2] + s23 * R_l[2][2]
                r21 = s1 * R_l[0][0] - c1 * R_l[1][0]
                r22 = s1 * R_l[0][1] - c1 * R_l[1][1]
                r23 = s1 * R_l[0][2] - c1 * R_l[1][2]
                r33 = c1 * s23 * R_l[0][2] + s1 * s23 * R_l[1][2] - c23 * R_l[2][2]
                s5 = math.hypot(r13, r23)

                if s5 < wrist_sing_tol:
                    singular_rejected += 2
                    near_sing_any = True
                    continue

                is_near_sing = s5 < WRIST_NEAR_SING_S5_TOL
                if is_near_sing:
                    near_sing_any = True

                for sw in (1.0, -1.0):
                    reachable_branches += 1
                    c4 = sw * r13 / s5
                    s4 = sw * r23 / s5
                    th4 = wrap_pi(math.atan2(s4, c4))
                    th5 = wrap_pi(math.atan2(c4 * r13 + s4 * r23, r33))
                    th6 = wrap_pi(math.atan2(-s4 * r11 + c4 * r21, -s4 * r12 + c4 * r22))

                    raw_angles = (th1, th2, th3, th4, th5, th6)
                    per_joint_choices = [self._fit_joint_variants(raw_angles[j], j) for j in range(6)]
                    if any(len(ch) == 0 for ch in per_joint_choices):
                        limit_rejected += 1
                        continue

                    # Non-periodic joints have 1 value; Joint 6 (periodic) may have up to 3 values (q, q+-2pi)
                    # Keep combinations in valid range, preferring closest to q_ref for single-call usage while retaining all for DP
                    for q6_val in per_joint_choices[5]:
                        for q4_val in per_joint_choices[3]:
                            cand_q = np.array([
                                per_joint_choices[0][0],
                                per_joint_choices[1][0],
                                per_joint_choices[2][0],
                                q4_val,
                                per_joint_choices[4][0],
                                q6_val,
                            ], dtype=np.float64)
                            valid_cands.append({
                                "q": cand_q,
                                "branch": (int(sg), int(el_sign), int(sw)),
                                "near_singular": is_near_sing,
                                "s5": float(s5),
                            })

        if valid_cands:
            return {
                "status": "IK_OK",
                "candidates": valid_cands,
                "reason": "NEAR_WRIST_SINGULARITY" if all(c["near_singular"] for c in valid_cands) else "",
                "near_singular": near_sing_any,
                "singular_branches_skipped": singular_rejected,
            }
        if singular_rejected > 0 and limit_rejected == 0:
            return {"status": "IK_SINGULAR", "candidates": [], "reason": f"Kỳ dị cổ tay (|sin(q5)| < {wrist_sing_tol:.0e})", "near_singular": True, "singular_branches_skipped": singular_rejected}
        if limit_rejected > 0 and singular_rejected > 0:
            return {"status": "IK_SINGULAR", "candidates": [], "reason": f"Nhánh khả dĩ gặp kỳ dị cổ tay hoặc vượt giới hạn khớp (sing={singular_rejected}, lim={limit_rejected})", "near_singular": True, "singular_branches_skipped": singular_rejected}
        if limit_rejected > 0:
            return {"status": "IK_LIMIT_VIOLATION", "candidates": [], "reason": f"Trong tầm với nhưng cả {limit_rejected} nhánh đều vượt giới hạn khớp", "near_singular": near_sing_any, "singular_branches_skipped": 0}
        return {"status": "IK_UNREACHABLE", "candidates": [], "reason": "Ngoài tầm với hình học của cánh tay robot", "near_singular": False, "singular_branches_skipped": 0}


def verify_fk_ik_mathematical(model: RobotModel, seed: int = 20261203) -> Dict[str, Any]:
    """LỆNH 05 mandatory math audit: round-trip q->FK->pose->IK->FK plus boundary, singularity, unreachable, invalid SO(3)."""
    rng = np.random.default_rng(seed)
    n_interior = 250
    max_pos_err = 0.0
    max_rot_err = 0.0
    tested_interior = 0
    for _ in range(n_interior):
        q = np.array([rng.uniform(model.q_min_rad[j] + 0.02, model.q_max_rad[j] - 0.02) for j in range(6)], dtype=np.float64)
        # Skip accidental wrist singularity in random sampling
        if abs(math.sin(q[4])) < 1e-3:
            q[4] = math.radians(-45.0)
        T = model.fk_all(q)[6]
        res = model.ik_candidates(T, q_ref_rad=q)
        assert res["status"] == "IK_OK" and res["candidates"], f"Interior IK failed: {res}"
        best = min(res["candidates"], key=lambda c: model.joint_distance(c["q"], q)[0])
        T_fk = model.fk_all(best["q"])[6]
        pe = float(np.linalg.norm(T_fk[:3, 3] - T[:3, 3]))
        re_ = geodesic_angle_deg(T_fk[:3, :3], T[:3, :3])
        max_pos_err = max(max_pos_err, pe)
        max_rot_err = max(max_rot_err, re_)
        tested_interior += 1

    # Boundary-near configurations (+-0.5 deg inside joint limits)
    boundary_configs = [
        [model.spec.q_min_deg[0] + 0.5, model.spec.q_min_deg[1] + 0.5, model.spec.q_min_deg[2] + 0.5, -175.0, -45.0, model.spec.q_min_deg[5] + 0.5],
        [model.spec.q_max_deg[0] - 0.5, model.spec.q_max_deg[1] - 0.5, model.spec.q_max_deg[2] - 0.5, 175.0, 45.0, model.spec.q_max_deg[5] - 0.5],
    ]
    boundary_max_pos = 0.0
    boundary_max_rot = 0.0
    for qd in boundary_configs:
        qr = np.radians(qd)
        T = model.fk_all(qr)[6]
        res = model.ik_candidates(T, q_ref_rad=qr)
        assert res["status"] == "IK_OK" and res["candidates"]
        best = min(res["candidates"], key=lambda c: model.joint_distance(c["q"], qr)[0])
        T_fk = model.fk_all(best["q"])[6]
        boundary_max_pos = max(boundary_max_pos, float(np.linalg.norm(T_fk[:3, 3] - T[:3, 3])))
        boundary_max_rot = max(boundary_max_rot, geodesic_angle_deg(T_fk[:3, :3], T[:3, :3]))

    # Shoulder singularity check: wrist center on axis 1 (xc=0, yc=0, reachable zc -> h=0 -> IK_SINGULAR on all branches)
    T_sh = se3_from_rpy_xyz([0.0, 0.0, 500.0 + model.d[5]], [180.0, 0.0, 0.0])
    sh_res = model.ik_candidates(T_sh)
    assert sh_res["status"] == "IK_SINGULAR"

    # Wrist singularity check: branch with q5 = 0 is skipped (or IK_SINGULAR when only that branch is in limits)
    T_ws_only = model.fk_all(np.radians([0.0, 140.0, 80.0, 0.0, 0.0, 0.0]))[6]
    ws_res = model.ik_candidates(T_ws_only)
    assert ws_res["near_singular"] and ws_res.get("singular_branches_skipped", 0) > 0

    # Near singularity warning check (q5 = 0.2 deg -> s5 ~ 0.0035 < 0.01)
    T_near = model.fk_all(np.radians([0.0, 60.0, 10.0, 20.0, 0.2, -30.0]))[6]
    near_res = model.ik_candidates(T_near)
    assert near_res["status"] == "IK_OK" and near_res["near_singular"]

    # Unreachable far point
    T_far = se3_from_rpy_xyz([5000.0, 0.0, 500.0], [180.0, 0.0, 0.0])
    far_res = model.ik_candidates(T_far)
    assert far_res["status"] == "IK_UNREACHABLE"

    # Invalid non-SO(3) rotation matrix
    T_bad = np.eye(4, dtype=np.float64)
    T_bad[0, 0] = 2.0
    bad_res = model.ik_candidates(T_bad)
    assert bad_res["status"] == "IK_INVALID_INPUT"

    ok = (
        max_pos_err < FK_POS_VERIFY_TOL_MM
        and max_rot_err < FK_ROT_VERIFY_TOL_DEG
        and boundary_max_pos < FK_POS_VERIFY_TOL_MM
        and boundary_max_rot < FK_ROT_VERIFY_TOL_DEG
    )
    return {
        "ok": ok,
        "tested_interior": tested_interior,
        "max_pos_err_mm": max_pos_err,
        "max_rot_err_deg": max_rot_err,
        "boundary_max_pos_err_mm": boundary_max_pos,
        "boundary_max_rot_err_deg": boundary_max_rot,
        "shoulder_singularity_status": sh_res["status"],
        "wrist_singularity_status": ws_res["status"],
        "wrist_singular_branches_skipped": ws_res.get("singular_branches_skipped", 0),
        "near_singularity_flagged": near_res["near_singular"],
        "unreachable_status": far_res["status"],
        "invalid_so3_status": bad_res["status"],
        "thresholds": {
            "fk_pos_tol_mm": FK_POS_VERIFY_TOL_MM,
            "fk_rot_tol_deg": FK_ROT_VERIFY_TOL_DEG,
            "wrist_sing_s5_tol": WRIST_SINGULAR_S5_TOL,
            "wrist_near_sing_s5_tol": WRIST_NEAR_SING_S5_TOL,
            "shoulder_sing_h_tol_mm": SHOULDER_SING_H_TOL_MM,
        },
        "physical_claim": False,
        "note": "Toan hoc DH FK->IK->FK chi kiem chung tinh nhat quan giai tich, khong phai do chinh xac robot vat ly.",
    }


def _extract_b0_pose(row: Dict[str, Any]) -> Tuple[bool, Optional[np.ndarray], Dict[str, Any]]:
    """Extract SE(3) T_B0_B from an Excel/CSV/JSONL trajectory row preferring quaternion over Euler."""
    st = str(row.get("pose_status", "TRACKING_LOST"))
    acc_raw = row.get("accepted_intrinsic")
    acc = (acc_raw in (True, "True", "true", 1, "1")) or (
        acc_raw is None and st in VALID_B0_STATUSES and row.get("X_mm") is not None
    )
    x = row.get("X_mm", row.get("x_B0_mm", row.get("x_rel_mm")))
    y = row.get("Y_mm", row.get("y_B0_mm", row.get("y_rel_mm")))
    z = row.get("Z_mm", row.get("z_B0_mm", row.get("z_rel_mm")))
    qx = row.get("qx", row.get("qx_B0", row.get("qx_rel")))
    qy = row.get("qy", row.get("qy_B0", row.get("qy_rel")))
    qz = row.get("qz", row.get("qz_B0", row.get("qz_rel")))
    qw = row.get("qw", row.get("qw_B0", row.get("qw_rel")))
    roll = row.get("Roll_deg", row.get("roll_B0_deg", row.get("roll_rel_deg")))
    pitch = row.get("Pitch_deg", row.get("pitch_B0_deg", row.get("pitch_rel_deg")))
    yaw = row.get("Yaw_deg", row.get("yaw_B0_deg", row.get("yaw_rel_deg")))

    vals = [x, y, z]
    if (not acc) or st not in VALID_B0_STATUSES or any(v is None or v == "" for v in vals):
        return False, None, {"pose_status": st, "accepted_intrinsic": False}
    try:
        xyz = [float(x), float(y), float(z)]
        if not all(math.isfinite(v) for v in xyz):
            return False, None, {"pose_status": st, "accepted_intrinsic": False}
        has_q = all(v is not None and v != "" and math.isfinite(float(v)) for v in (qx, qy, qz, qw))
        if has_q:
            q_arr = [float(qx), float(qy), float(qz), float(qw)]
            T = se3_from_quat_xyz(xyz, q_arr)
            r_deg, p_deg, y_deg = R_to_rpy_deg(T[:3, :3])
            q_out = q_arr
        else:
            r_deg, p_deg, y_deg = float(roll), float(pitch), float(yaw)
            T = se3_from_rpy_xyz(xyz, [r_deg, p_deg, y_deg])
            q_out = R_to_quat(T[:3, :3]).tolist()
    except Exception:
        return False, None, {"pose_status": st, "accepted_intrinsic": False}

    return True, T, {
        "pose_status": st,
        "accepted_intrinsic": True,
        "xyz": xyz,
        "rpy": [r_deg, p_deg, y_deg],
        "quat": q_out,
    }


def _solve_segment_dp(
    model: RobotModel,
    seg_candidates: List[List[Dict[str, Any]]],
    q_init_rad: Sequence[float],
    branch_jump_rad: float,
    seg_dt_s: Optional[Sequence[Optional[float]]] = None,
) -> Tuple[List[Dict[str, Any]], bool]:
    """Select minimum time-weighted velocity DP sequence inside a contiguous segment.

    Returns (chosen_candidates, has_continuous_no_jump_chain).
    Because any step exceeding branch_jump_rad adds jump_penalty (1e6) while realistic
    continuous steps cost < 1e4, if the DP optimum contains a jump then NO jump-free
    continuous branch chain exists across the segment under branch_jump_rad.
    """
    n = len(seg_candidates)
    if n == 0:
        return [], True
    branch_change_penalty = 1e4
    jump_penalty = 1e6

    pos_dts = [float(d) for d in (seg_dt_s or []) if d is not None and math.isfinite(float(d)) and float(d) > 1e-6]
    ref_dt = float(np.median(pos_dts)) if pos_dts else (1.0 / 30.0)

    prev_costs: List[float] = []
    for c in seg_candidates[0]:
        dist2 = sum((float(c["q"][j]) - float(q_init_rad[j])) ** 2 for j in range(6))
        prev_costs.append(dist2)

    backptrs: List[List[int]] = []
    for k in range(1, n):
        cur_cands = seg_candidates[k]
        prv_cands = seg_candidates[k - 1]
        raw_dt = seg_dt_s[k - 1] if (seg_dt_s is not None and k - 1 < len(seg_dt_s)) else None
        dt_k = float(raw_dt) if (raw_dt is not None and math.isfinite(float(raw_dt)) and float(raw_dt) > 1e-6) else ref_dt
        # Time-aware step weighting: proportional to integral ||dq/dt||^2 dt = ||dq||^2 / (dt_k / ref_dt)
        dt_scale = max(dt_k / max(ref_dt, 1e-6), 1e-3)

        cur_costs: List[float] = []
        bptr: List[int] = []
        for c in cur_cands:
            qc = c["q"]
            bc = c["branch"]
            best_cost = math.inf
            best_pi = 0
            for pi, p in enumerate(prv_cands):
                qp = p["q"]
                d2 = 0.0
                mx = 0.0
                for j in range(6):
                    dj = abs(float(qc[j]) - float(qp[j]))
                    d2 += dj * dj
                    if dj > mx:
                        mx = dj
                cost = prev_costs[pi] + (d2 / dt_scale)
                if p["branch"] != bc:
                    cost += branch_change_penalty
                if mx > branch_jump_rad:
                    cost += jump_penalty
                if cost < best_cost:
                    best_cost = cost
                    best_pi = pi
            cur_costs.append(best_cost)
            bptr.append(best_pi)
        prev_costs = cur_costs
        backptrs.append(bptr)

    idx = int(min(range(len(prev_costs)), key=lambda i: prev_costs[i]))
    no_jump_chain = prev_costs[idx] < jump_penalty
    chosen: List[Optional[Dict[str, Any]]] = [None] * n
    for k in range(n - 1, -1, -1):
        chosen[k] = seg_candidates[k][idx]
        if k > 0:
            idx = backptrs[k - 1][idx]
    return chosen, bool(no_jump_chain)  # type: ignore[return-value]


def _compute_segment_motion_derivatives(
    q_seg_deg: np.ndarray,
    t_seg_s: List[Optional[float]],
) -> Tuple[List[List[Optional[float]]], List[List[Optional[float]]], List[str], List[Optional[float]], List[Optional[float]]]:
    """Compute exact non-uniform finite-difference joint velocity/acceleration strictly inside one contiguous segment.

    Never crosses segment boundaries/gaps. Returns:
        dq_deg_s, ddq_deg_s2, diff_method, diff_dt_s, step_dt_s
    """
    m = len(q_seg_deg)
    dq_out: List[List[Optional[float]]] = [[None] * 6 for _ in range(m)]
    ddq_out: List[List[Optional[float]]] = [[None] * 6 for _ in range(m)]
    methods = ["NONE"] * m
    diff_dt: List[Optional[float]] = [None] * m
    step_dt: List[Optional[float]] = [None] * m

    if m < 2 or any(t is None or not math.isfinite(float(t)) for t in t_seg_s):
        if m == 1:
            methods[0] = "SINGLE_SAMPLE_NO_DERIVATIVE"
        else:
            for k in range(m):
                methods[k] = "MISSING_TIMESTAMP_NO_DERIVATIVE"
        return dq_out, ddq_out, methods, diff_dt, step_dt

    ts = [float(t) for t in t_seg_s]  # type: ignore[arg-type]
    for k in range(1, m):
        dt = ts[k] - ts[k - 1]
        if dt > 1e-6:
            step_dt[k] = dt

    if any(step_dt[k] is None for k in range(1, m)):
        for k in range(m):
            methods[k] = "NON_MONOTONIC_TIME_NO_DERIVATIVE"
        return dq_out, ddq_out, methods, diff_dt, step_dt

    # First sample: forward difference
    h1_0 = ts[1] - ts[0]
    dq_out[0] = ((q_seg_deg[1] - q_seg_deg[0]) / h1_0).tolist()
    methods[0] = "FWD_DIFF"
    diff_dt[0] = h1_0

    # Last sample: backward difference
    h0_last = ts[-1] - ts[-2]
    dq_out[-1] = ((q_seg_deg[-1] - q_seg_deg[-2]) / h0_last).tolist()
    methods[-1] = "BWD_DIFF"
    diff_dt[-1] = h0_last

    # Interior samples (m >= 3): exact 3-point Lagrange derivative for non-uniform dt
    for k in range(1, m - 1):
        h0 = ts[k] - ts[k - 1]
        h1 = ts[k + 1] - ts[k]
        denom = h0 + h1
        c_prev = -h1 / (h0 * denom)
        c_curr = (h1 - h0) / (h0 * h1)
        c_next = h0 / (h1 * denom)
        dq_k = c_prev * q_seg_deg[k - 1] + c_curr * q_seg_deg[k] + c_next * q_seg_deg[k + 1]
        ddq_k = 2.0 * (
            q_seg_deg[k - 1] / (h0 * denom)
            - q_seg_deg[k] / (h0 * h1)
            + q_seg_deg[k + 1] / (h1 * denom)
        )
        dq_out[k] = dq_k.tolist()
        ddq_out[k] = ddq_k.tolist()
        methods[k] = "CENTRAL_3PT_NONUNIFORM"
        diff_dt[k] = 0.5 * denom

    return dq_out, ddq_out, methods, diff_dt, step_dt


def solve_trajectory_ik(
    b0_rows: List[Dict[str, Any]],
    T_R_B0: np.ndarray,
    T_F_B: np.ndarray,
    model: RobotModel,
    placement_status: str = "SIMULATION_ONLY_ASSUMED_PLACEMENT",
    q_home_deg: Optional[Sequence[float]] = None,
    branch_jump_deg: float = DEFAULT_BRANCH_JUMP_DEG,
    spline_mid_refs_by_pair: Optional[Dict[Tuple[int, int], List[Dict[str, Any]]]] = None,
) -> Dict[str, Any]:
    """Transform B0 -> Robot F, solve time-aware segmented DP IK, compute within-segment kinematics & FK verify."""
    t_total0 = time.perf_counter()
    q_home = np.radians(q_home_deg if q_home_deg is not None else model.spec.q_home_deg)
    branch_jump_rad = math.radians(branch_jump_deg)

    # Stage 1: Coordinate transformations B0 -> R_F
    t_tf0 = time.perf_counter()
    n = len(b0_rows)
    targets: List[Optional[np.ndarray]] = [None] * n
    b0_info: List[Dict[str, Any]] = []
    target_meta: List[Dict[str, Any]] = []
    prev_q_target: Optional[np.ndarray] = None
    tf_per_frame_ms: List[float] = []

    frame_ids: List[Optional[int]] = []
    curve_sample_ids: List[Optional[int]] = []
    timestamps_s: List[Optional[float]] = []
    ref_frames: List[str] = []
    is_curve_flags: List[bool] = []
    source_seg_ids: List[Optional[int]] = []
    raw_dts: List[float] = []

    for i, row in enumerate(b0_rows):
        tf_s = time.perf_counter()
        raw_fid = row["frame_id"] if "frame_id" in row else i
        fid: Optional[int] = int(raw_fid) if (raw_fid is not None and raw_fid != "") else None
        ts_raw = row.get("timestamp_s")
        ts_val = float(ts_raw) if (ts_raw is not None and ts_raw != "" and math.isfinite(float(ts_raw))) else None
        rf_val = str(row.get("ref_frame") or row.get("reference_frame") or row.get("coordinate_frame") or "")
        is_crv = bool(row.get("is_curve_sample"))
        src_seg = int(row["source_segment_id"]) if row.get("source_segment_id") is not None else None
        frame_ids.append(fid)
        csid_raw = row.get("curve_sample_id")
        curve_sample_ids.append(int(csid_raw) if (csid_raw is not None and csid_raw != "") else None)
        timestamps_s.append(ts_val)
        ref_frames.append(rf_val)
        is_curve_flags.append(is_crv)
        source_seg_ids.append(src_seg)
        if i > 0 and ts_val is not None and timestamps_s[i - 1] is not None:
            dt_obs = ts_val - timestamps_s[i - 1]  # type: ignore[operator]
            if dt_obs > 1e-6:
                raw_dts.append(dt_obs)

        valid, T_B0_B, info = _extract_b0_pose(row)
        b0_info.append(info)
        if not valid or T_B0_B is None:
            targets[i] = None
            target_meta.append({"valid": False})
        else:
            T_R_F = transform_B0_to_robot_F(T_R_B0, T_B0_B, T_F_B)
            targets[i] = T_R_F
            quat = R_to_quat(T_R_F[:3, :3], ref_q=prev_q_target)
            prev_q_target = quat
            rpy = R_to_rpy_deg(T_R_F[:3, :3])
            target_meta.append({
                "valid": True,
                "xyz": T_R_F[:3, 3].tolist(),
                "rpy": list(rpy),
                "quat": quat.tolist(),
            })
        tf_per_frame_ms.append((time.perf_counter() - tf_s) * 1000.0)
    transform_ms = (time.perf_counter() - t_tf0) * 1000.0
    median_dt_s = float(np.median(raw_dts)) if raw_dts else None

    # Stage 2: Analytic IK branch enumeration + time-aware segmented DP (breaks strictly on gaps/discontinuities)
    t_ik0 = time.perf_counter()
    ik_raw_res: List[Optional[Dict[str, Any]]] = [None] * n
    ik_per_frame_ms: List[float] = []
    for i, T_R_F in enumerate(targets):
        fi0 = time.perf_counter()
        if T_R_F is None:
            ik_raw_res[i] = {"status": "INPUT_MISSING", "candidates": [], "reason": f"B0 missing ({b0_info[i]['pose_status']})", "near_singular": False}
        else:
            ik_raw_res[i] = model.ik_candidates(T_R_F, q_ref_rad=q_home)
        ik_per_frame_ms.append((time.perf_counter() - fi0) * 1000.0)

    chosen_q_rad: List[Optional[np.ndarray]] = [None] * n
    chosen_branch: List[str] = [""] * n
    near_singular_flags: List[bool] = [False] * n
    segment_ids: List[int] = [0] * n
    prior_reset_flags: List[bool] = [False] * n
    branch_jump_flags: List[bool] = [False] * n
    segment_continuous_flags: List[bool] = [False] * n
    segment_break_reasons: List[str] = [""] * n
    segment_start_policies: List[str] = [""] * n
    ik_statuses: List[str] = [str(r["status"]) for r in ik_raw_res]  # type: ignore[index]
    ik_reasons: List[str] = [str(r["reason"]) for r in ik_raw_res]    # type: ignore[index]
    dq_rows: List[List[Optional[float]]] = [[None] * 6 for _ in range(n)]
    ddq_rows: List[List[Optional[float]]] = [[None] * 6 for _ in range(n)]
    diff_methods: List[str] = ["NONE"] * n
    diff_dts: List[Optional[float]] = [None] * n
    step_dts: List[Optional[float]] = [None] * n
    min_limit_margins: List[Optional[float]] = [None] * n

    def _break_reason_between(prev_i: int, cur_i: int) -> Optional[str]:
        if cur_i != prev_i + 1:
            return "GAP_AFTER_MISSING_OR_IK_ERROR"
        if is_curve_flags[prev_i] or is_curve_flags[cur_i]:
            if source_seg_ids[cur_i] != source_seg_ids[prev_i]:
                return "CURVE_SEGMENT_SPLIT"
        else:
            fp, fc = frame_ids[prev_i], frame_ids[cur_i]
            if fp is None or fc is None or fc != fp + 1:
                return "FRAME_ID_DISCONTINUITY"
        t_p, t_c = timestamps_s[prev_i], timestamps_s[cur_i]
        if t_p is not None and t_c is not None:
            dt_pc = t_c - t_p
            if dt_pc <= 1e-6:
                return "PTS_TIME_NON_MONOTONIC"
            if median_dt_s is not None and dt_pc > max(2.2 * median_dt_s, median_dt_s + 0.04):
                return "PTS_TIME_GAP"
        if ref_frames[cur_i] != ref_frames[prev_i]:
            return "REFERENCE_FRAME_SWITCH"
        return None

    segment_summaries: List[Dict[str, Any]] = []
    seg_id = 0
    idx = 0
    last_valid_q: Optional[np.ndarray] = None
    last_ok_idx: Optional[int] = None
    saw_gap_or_error_before = False
    while idx < n:
        if ik_statuses[idx] != "IK_OK":
            saw_gap_or_error_before = True
            idx += 1
            continue
        start = idx
        if seg_id == 0:
            brk_reason = "INITIAL_SEGMENT" if not saw_gap_or_error_before else "INITIAL_SEGMENT_AFTER_LEADING_GAP"
        elif last_ok_idx is not None:
            brk_reason = _break_reason_between(last_ok_idx, start) or "SEGMENT_SPLIT"
        else:
            brk_reason = "SEGMENT_SPLIT"

        idx += 1
        while idx < n and ik_statuses[idx] == "IK_OK":
            if _break_reason_between(idx - 1, idx) is not None:
                break
            idx += 1
        end = idx
        seg_id += 1

        seg_cands = [ik_raw_res[k]["candidates"] for k in range(start, end)]  # type: ignore[index]
        seg_dts = [
            (timestamps_s[k] - timestamps_s[k - 1])  # type: ignore[operator]
            if (timestamps_s[k] is not None and timestamps_s[k - 1] is not None)
            else None
            for k in range(start + 1, end)
        ]

        if seg_id == 1:
            ref_q = q_home
            start_policy = "Q_HOME_INITIAL"
        else:
            ref_q = last_valid_q if last_valid_q is not None else q_home
            start_policy = "PRE_GAP_POSE_TIEBREAK_NO_CROSS_GAP_MOTION"

        seg_chosen, seg_cont = _solve_segment_dp(model, seg_cands, ref_q, branch_jump_rad, seg_dt_s=seg_dts)
        seg_q_deg = np.degrees(np.vstack([ch["q"] for ch in seg_chosen]))
        seg_t_s = [timestamps_s[k] for k in range(start, end)]
        seg_dq, seg_ddq, seg_dm, seg_ddt, seg_sdt = _compute_segment_motion_derivatives(seg_q_deg, seg_t_s)

        seg_jumps = 0
        seg_near_sing = 0
        seg_min_marg = math.inf
        seg_max_dq_s = 0.0
        seg_max_ddq_s2 = 0.0

        for offset, ch in enumerate(seg_chosen):
            k = start + offset
            chosen_q_rad[k] = ch["q"]
            chosen_branch[k] = f"({ch['branch'][0]:+d},{ch['branch'][1]:+d},{ch['branch'][2]:+d})"
            near_singular_flags[k] = bool(ch["near_singular"])
            segment_ids[k] = seg_id
            segment_continuous_flags[k] = bool(seg_cont)
            segment_break_reasons[k] = brk_reason if offset == 0 else ""
            segment_start_policies[k] = start_policy if offset == 0 else ""
            dq_rows[k] = seg_dq[offset]
            ddq_rows[k] = seg_ddq[offset]
            diff_methods[k] = seg_dm[offset]
            diff_dts[k] = seg_ddt[offset]
            step_dts[k] = seg_sdt[offset]

            qd_k = seg_q_deg[offset]
            marg_k = min(
                min(float(qd_k[j]) - model.spec.q_min_deg[j], model.spec.q_max_deg[j] - float(qd_k[j]))
                for j in range(6)
            )
            min_limit_margins[k] = marg_k
            seg_min_marg = min(seg_min_marg, marg_k)
            if near_singular_flags[k]:
                seg_near_sing += 1
            for dv in seg_dq[offset]:
                if dv is not None:
                    seg_max_dq_s = max(seg_max_dq_s, abs(float(dv)))
            for ddv in seg_ddq[offset]:
                if ddv is not None:
                    seg_max_ddq_s2 = max(seg_max_ddq_s2, abs(float(ddv)))

            if offset == 0 and seg_id > 1:
                prior_reset_flags[k] = True
            if offset > 0:
                _, mx = model.joint_distance(seg_chosen[offset - 1]["q"], ch["q"])
                if mx > branch_jump_rad:
                    branch_jump_flags[k] = True
                    seg_jumps += 1
                    tag = f"NO_CONTINUOUS_CHAIN_JUMP({math.degrees(mx):.1f}deg)" if not seg_cont else f"BRANCH_JUMP({math.degrees(mx):.1f}deg)"
                    ik_reasons[k] = (ik_reasons[k] + "; " if ik_reasons[k] else "") + tag

        segment_summaries.append({
            "segment_id": seg_id,
            "frame_start": frame_ids[start],
            "frame_end": frame_ids[end - 1],
            "sample_count": end - start,
            "t_start_s": timestamps_s[start],
            "t_end_s": timestamps_s[end - 1],
            "duration_s": (timestamps_s[end - 1] - timestamps_s[start]) if (timestamps_s[start] is not None and timestamps_s[end - 1] is not None) else None,
            "continuous_no_jump": bool(seg_cont),
            "jump_count": seg_jumps,
            "near_singular_count": seg_near_sing,
            "min_limit_margin_deg": round(seg_min_marg, 4) if math.isfinite(seg_min_marg) else None,
            "max_abs_dq_deg_s": round(seg_max_dq_s, 3) if seg_max_dq_s > 0.0 else None,
            "max_abs_ddq_deg_s2": round(seg_max_ddq_s2, 3) if seg_max_ddq_s2 > 0.0 else None,
            "segment_break_reason": brk_reason,
            "segment_start_policy": start_policy,
            "vel_acc_collision_status": "NOT_ASSESSED",
        })
        last_valid_q = seg_chosen[-1]["q"]
        last_ok_idx = end - 1

    ik_ms = (time.perf_counter() - t_ik0) * 1000.0

    # Stage 3: Batch FK verification for all IK_OK frames (LỆNH 05 / LỆNH 06 / LỆNH 09)
    t_fk0 = time.perf_counter()
    ok_indices = [i for i, q in enumerate(chosen_q_rad) if q is not None]
    fk_results: Dict[int, Dict[str, Any]] = {}
    if ok_indices:
        Q_mat = np.vstack([chosen_q_rad[i] for i in ok_indices])  # type: ignore[arg-type]
        T_fk_batch = model.fk_batch(Q_mat)
        prev_fq: Optional[np.ndarray] = None
        for idx_pos, frame_pos in enumerate(ok_indices):
            T_fk = T_fk_batch[idx_pos]
            T_tgt = targets[frame_pos]
            assert T_tgt is not None
            pos_err = float(np.linalg.norm(T_fk[:3, 3] - T_tgt[:3, 3]))
            rot_err = geodesic_angle_deg(T_fk[:3, :3], T_tgt[:3, :3])
            fq = R_to_quat(T_fk[:3, :3], ref_q=prev_fq)
            prev_fq = fq
            frpy = R_to_rpy_deg(T_fk[:3, :3])
            v_ok = (pos_err <= FK_POS_VERIFY_TOL_MM) and (rot_err <= FK_ROT_VERIFY_TOL_DEG)
            fk_results[frame_pos] = {
                "valid": True,
                "xyz": T_fk[:3, 3].tolist(),
                "rpy": list(frpy),
                "quat": fq.tolist(),
                "pos_err_mm": pos_err,
                "rot_err_deg": rot_err,
                "fk_verify_ok": v_ok,
            }
    fk_ms = (time.perf_counter() - t_fk0) * 1000.0

    # Assemble row-aligned output timeline (never dropping missing frames!)
    out_rows: List[Dict[str, Any]] = []
    segs_continuous = sum(1 for s in segment_summaries if s["continuous_no_jump"])
    segs_with_jump = len(segment_summaries) - segs_continuous
    counts = {
        "source_frames": n,
        "valid_b0_frames": 0,
        "IK_OK": 0,
        "IK_UNREACHABLE": 0,
        "IK_SINGULAR": 0,
        "IK_LIMIT_VIOLATION": 0,
        "IK_INVALID_INPUT": 0,
        "INPUT_MISSING": 0,
        "near_singular_ok": 0,
        "branch_jumps": 0,
        "fk_verify_pass": 0,
        "fk_verify_fail": 0,
        "segments_count": seg_id,
        "segments_continuous_count": segs_continuous,
        "segments_with_jump_count": segs_with_jump,
        "vel_acc_collision_status": "NOT_ASSESSED",
        "solver_algorithm_version": SOLVER_ALGORITHM_VERSION,
        "solver_causality": SOLVER_CAUSALITY,
    }
    max_fk_pos_err = 0.0
    max_fk_rot_err = 0.0
    max_abs_dq_traj = 0.0
    vel_spike_gt240 = 0
    min_traj_margin = math.inf

    # Track per-segment velocity spikes (>240 deg/s diagnostic threshold using real dt) and dense inter-knot FK deviation
    inter_pos_errs: List[float] = []
    inter_rot_errs: List[float] = []
    inter_tip_errs: List[float] = []
    inter_spline_pos_errs: List[float] = []
    inter_spline_rot_errs: List[float] = []
    inter_spline_tip_errs: List[float] = []
    r_tip_in_F = T_F_B[:3, :3] @ np.array([0.0, 0.0, -88.0], dtype=np.float64) + T_F_B[:3, 3]
    inter_pairs_q0: List[np.ndarray] = []
    inter_pairs_q1: List[np.ndarray] = []
    inter_pairs_T0: List[np.ndarray] = []
    inter_pairs_T1: List[np.ndarray] = []
    inter_pairs_csid: List[Tuple[Optional[int], Optional[int]]] = []
    for k_i in range(1, n):
        if (
            chosen_q_rad[k_i - 1] is not None
            and chosen_q_rad[k_i] is not None
            and segment_ids[k_i] == segment_ids[k_i - 1]
            and segment_ids[k_i] > 0
            and not branch_jump_flags[k_i]
        ):
            inter_pairs_q0.append(chosen_q_rad[k_i - 1])  # type: ignore[arg-type]
            inter_pairs_q1.append(chosen_q_rad[k_i])      # type: ignore[arg-type]
            inter_pairs_T0.append(targets[k_i - 1])       # type: ignore[arg-type]
            inter_pairs_T1.append(targets[k_i])           # type: ignore[arg-type]
            inter_pairs_csid.append((curve_sample_ids[k_i - 1], curve_sample_ids[k_i]))

    if inter_pairs_q0:
        from scipy.spatial.transform import Rotation as _Rot

        subdiv_s = (0.25, 0.50, 0.75)
        q_interp_list: List[np.ndarray] = []
        for q0_a, q1_a in zip(inter_pairs_q0, inter_pairs_q1):
            for s_f in subdiv_s:
                q_interp_list.append((1.0 - s_f) * q0_a + s_f * q1_a)
        T_fk_mid_all = model.fk_batch(np.vstack(q_interp_list))
        m_idx = 0
        for pair_idx, (T0_p, T1_p) in enumerate(zip(inter_pairs_T0, inter_pairs_T1)):
            R0_p, p0_p = T0_p[:3, :3], T0_p[:3, 3]
            R1_p, p1_p = T1_p[:3, :3], T1_p[:3, 3]
            dR = _Rot.from_matrix(R0_p.T @ R1_p).as_rotvec()
            tip0_p = p0_p + R0_p @ r_tip_in_F
            tip1_p = p1_p + R1_p @ r_tip_in_F
            cs_pair = inter_pairs_csid[pair_idx]
            sp_refs = spline_mid_refs_by_pair.get(cs_pair) if (spline_mid_refs_by_pair and cs_pair[0] is not None and cs_pair[1] is not None) else None
            for s_idx, s_f in enumerate(subdiv_s):
                Tf_m = T_fk_mid_all[m_idx]
                m_idx += 1
                p_ch = (1.0 - s_f) * p0_p + s_f * p1_p
                R_ch = R0_p @ _Rot.from_rotvec(s_f * dR).as_matrix()
                tip_ch = (1.0 - s_f) * tip0_p + s_f * tip1_p
                tip_fk = Tf_m[:3, 3] + Tf_m[:3, :3] @ r_tip_in_F
                inter_pos_errs.append(float(np.linalg.norm(Tf_m[:3, 3] - p_ch)))
                inter_rot_errs.append(geodesic_angle_deg(Tf_m[:3, :3], R_ch))
                inter_tip_errs.append(float(np.linalg.norm(tip_fk - tip_ch)))
                if sp_refs and s_idx < len(sp_refs):
                    ref_sp = sp_refs[s_idx]
                    T_B0_B_sp = np.eye(4, dtype=np.float64)
                    T_B0_B_sp[:3, :3] = quat_to_R(ref_sp["quat"])
                    T_B0_B_sp[:3, 3] = np.asarray(ref_sp["marker_xyz"], dtype=np.float64)
                    T_R_F_sp = transform_B0_to_robot_F(T_R_B0, T_B0_B_sp, T_F_B)
                    tip_sp_R = T_R_B0[:3, :3] @ np.asarray(ref_sp["tip_xyz"], dtype=np.float64) + T_R_B0[:3, 3]
                    inter_spline_pos_errs.append(float(np.linalg.norm(Tf_m[:3, 3] - T_R_F_sp[:3, 3])))
                    inter_spline_rot_errs.append(geodesic_angle_deg(Tf_m[:3, :3], T_R_F_sp[:3, :3]))
                    inter_spline_tip_errs.append(float(np.linalg.norm(tip_fk - tip_sp_R)))

    for i, src_row in enumerate(b0_rows):
        b0i = b0_info[i]
        tm = target_meta[i]
        ik_st = ik_statuses[i]
        counts[ik_st] = counts.get(ik_st, 0) + 1
        if b0i["accepted_intrinsic"]:
            counts["valid_b0_frames"] += 1
        if ik_st == "IK_OK" and near_singular_flags[i]:
            counts["near_singular_ok"] += 1
        if branch_jump_flags[i]:
            counts["branch_jumps"] += 1

        q_deg = np.degrees(chosen_q_rad[i]).tolist() if chosen_q_rad[i] is not None else [None] * 6
        fk_d = fk_results.get(i)
        if fk_d is not None:
            max_fk_pos_err = max(max_fk_pos_err, fk_d["pos_err_mm"])
            max_fk_rot_err = max(max_fk_rot_err, fk_d["rot_err_deg"])
            if fk_d["fk_verify_ok"]:
                counts["fk_verify_pass"] += 1
            else:
                counts["fk_verify_fail"] += 1
        if min_limit_margins[i] is not None:
            min_traj_margin = min(min_traj_margin, float(min_limit_margins[i]))
        row_max_dq = max((abs(float(v)) for v in dq_rows[i] if v is not None), default=0.0)
        if row_max_dq > 0.0:
            max_abs_dq_traj = max(max_abs_dq_traj, row_max_dq)
            if row_max_dq > 240.0:
                vel_spike_gt240 += 1

        fk_ok_i = bool(fk_d["fk_verify_ok"]) if fk_d else False
        cont_ok_i = (ik_st == "IK_OK") and bool(segment_continuous_flags[i]) and (not branch_jump_flags[i])

        raw_pts = src_row.get("pts")
        out_rows.append({
            "sample_id": int(src_row["sample_id"]) if src_row.get("sample_id") is not None else (i + 1),
            "sample_kind": str(src_row.get("sample_kind") or ("MEASURED_OR_DERIVED_FRAME" if frame_ids[i] is not None else "INTERPOLATED_NOT_MEASURED")),
            "source_frame_id": frame_ids[i],
            "left_frame_id": int(src_row["left_frame_id"]) if src_row.get("left_frame_id") is not None else frame_ids[i],
            "right_frame_id": int(src_row["right_frame_id"]) if src_row.get("right_frame_id") is not None else frame_ids[i],
            "frame_id": frame_ids[i],
            "pts": None if raw_pts is None else str(raw_pts),
            "time_base": str(src_row.get("time_base", "")),
            "timestamp_s": timestamps_s[i],
            "delta_t_s": float(src_row["delta_t_s"]) if src_row.get("delta_t_s") is not None else None,
            "b0_pose_status": b0i["pose_status"],
            "b0_accepted": bool(b0i["accepted_intrinsic"]),
            "b0_xyz": b0i.get("xyz", [None, None, None]),
            "b0_rpy": b0i.get("rpy", [None, None, None]),
            "b0_quat": b0i.get("quat", [None, None, None, None]),
            "target_valid": bool(tm["valid"]),
            "target_xyz": tm.get("xyz", [None, None, None]),
            "target_rpy": tm.get("rpy", [None, None, None]),
            "target_quat": tm.get("quat", [None, None, None, None]),
            "q_deg": q_deg,
            "dq_deg_s": dq_rows[i],
            "ddq_deg_s2": ddq_rows[i],
            "diff_method": diff_methods[i],
            "diff_dt_s": diff_dts[i],
            "step_dt_s": step_dts[i],
            "min_limit_margin_deg": min_limit_margins[i],
            "ik_status": ik_st,
            "ik_branch": chosen_branch[i],
            "near_singular": bool(near_singular_flags[i]),
            "prior_reset_after_gap": bool(prior_reset_flags[i]),
            "branch_jump": bool(branch_jump_flags[i]),
            "segment_continuous_ok": bool(segment_continuous_flags[i]),
            "segment_break_reason": segment_break_reasons[i],
            "segment_start_policy": segment_start_policies[i],
            "ik_reason": ik_reasons[i],
            "segment_id": segment_ids[i],
            "fk_valid": bool(fk_d is not None),
            "fk_xyz": fk_d["xyz"] if fk_d else [None, None, None],
            "fk_rpy": fk_d["rpy"] if fk_d else [None, None, None],
            "fk_quat": fk_d["quat"] if fk_d else [None, None, None, None],
            "fk_pos_err_mm": fk_d["pos_err_mm"] if fk_d else None,
            "fk_rot_err_deg": fk_d["rot_err_deg"] if fk_d else None,
            "fk_verify_ok": fk_d["fk_verify_ok"] if fk_d else None,
            # LỆNH 01 explicit attainment levels
            "visual_b0_ok": bool(b0i["accepted_intrinsic"]),
            "ik_limit_ok": (ik_st == "IK_OK"),
            "fk_reproduce_ok": fk_ok_i,
            "motion_continuous_ok": cont_ok_i,
            "vel_acc_collision_status": "NOT_ASSESSED",
            "placement_status": placement_status,
        })

    def _pstats(arr: List[float]) -> Dict[str, Optional[float]]:
        if not arr:
            return {"p50_ms": None, "p95_ms": None, "p99_ms": None, "max_ms": None}
        a = np.asarray(arr, dtype=np.float64)
        return {
            "p50_ms": round(float(np.percentile(a, 50)), 4),
            "p95_ms": round(float(np.percentile(a, 95)), 4),
            "p99_ms": round(float(np.percentile(a, 99)), 4),
            "max_ms": round(float(np.max(a)), 4),
        }

    total_ms = (time.perf_counter() - t_total0) * 1000.0
    valid_n = counts["valid_b0_frames"]
    counts["ik_coverage_over_valid_b0_pct"] = round(100.0 * counts["IK_OK"] / valid_n, 2) if valid_n > 0 else 0.0
    counts["ik_coverage_over_source_pct"] = round(100.0 * counts["IK_OK"] / n, 2) if n > 0 else 0.0
    counts["max_fk_pos_err_mm"] = max_fk_pos_err
    counts["max_fk_rot_err_deg"] = max_fk_rot_err
    counts["min_limit_margin_deg"] = round(min_traj_margin, 4) if math.isfinite(min_traj_margin) else None
    counts["visual_b0_ok"] = valid_n > 0
    counts["ik_all_valid_b0_ok"] = (valid_n > 0) and (counts["IK_OK"] == valid_n)
    counts["fk_reproduce_all_ok"] = (counts["IK_OK"] > 0) and (counts["fk_verify_fail"] == 0)
    counts["motion_continuous_all_ok"] = (counts["segments_count"] > 0) and (counts["branch_jumps"] == 0)
    counts["max_abs_dq_deg_s"] = round(max_abs_dq_traj, 3) if max_abs_dq_traj > 0.0 else None
    counts["vel_spike_gt240_deg_s_count"] = int(vel_spike_gt240)
    counts["inter_knot_fk_subdiv"] = 4 if inter_pos_errs else 0
    counts["inter_knot_max_pos_err_mm"] = round(float(max(inter_pos_errs)), 4) if inter_pos_errs else None
    counts["inter_knot_p95_pos_err_mm"] = round(float(np.percentile(inter_pos_errs, 95)), 4) if inter_pos_errs else None
    counts["inter_knot_max_rot_err_deg"] = round(float(max(inter_rot_errs)), 4) if inter_rot_errs else None
    counts["inter_knot_tip_max_pos_err_mm"] = round(float(max(inter_tip_errs)), 4) if inter_tip_errs else None
    counts["inter_knot_spline_max_pos_err_mm"] = round(float(max(inter_spline_pos_errs)), 4) if inter_spline_pos_errs else None
    counts["inter_knot_spline_p95_pos_err_mm"] = round(float(np.percentile(inter_spline_pos_errs, 95)), 4) if inter_spline_pos_errs else None
    counts["inter_knot_spline_max_rot_err_deg"] = round(float(max(inter_spline_rot_errs)), 4) if inter_spline_rot_errs else None
    counts["inter_knot_spline_tip_max_pos_err_mm"] = round(float(max(inter_spline_tip_errs)), 4) if inter_spline_tip_errs else None

    return {
        "rows": out_rows,
        "segment_summaries": segment_summaries,
        "summary": counts,
        "placement_status": placement_status,
        "robot_profile_id": model.spec.profile_id,
        "robot_config_hash": model.config_hash,
        "solver_algorithm_version": SOLVER_ALGORITHM_VERSION,
        "solver_causality": SOLVER_CAUSALITY,
        "T_R_B0": np.asarray(T_R_B0, dtype=np.float64).tolist(),
        "T_F_B": np.asarray(T_F_B, dtype=np.float64).tolist(),
        "T_B_F": invert_se3(T_F_B).tolist(),
        "timings_ms": {
            "transform_total_ms": round(transform_ms, 3),
            "ik_total_ms": round(ik_ms, 3),
            "fk_total_ms": round(fk_ms, 3),
            "solve_total_ms": round(total_ms, 3),
            "per_frame_transform": _pstats(tf_per_frame_ms),
            "per_frame_ik": _pstats(ik_per_frame_ms),
        },
    }
