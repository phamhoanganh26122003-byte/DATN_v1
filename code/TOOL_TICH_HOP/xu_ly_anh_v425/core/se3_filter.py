"""Causal constant-velocity SE(3) filter for the realtime XYZ + rotation channel.

Scope and labels
----------------
* Input is the measured marker-body pose ``T_camera_body`` of one frame (DIRECT_MULTI_MARKER,
  DIRECT_SINGLE_MARKER or OPTICAL_FLOW_PNP).  Output is a *separate* DERIVED channel
  (``*_filt`` columns, ``filter_status``); the measured columns are never modified.
* Strictly causal: only the current and past frames are used, so it can run live.
* Frames without a measurement return ``None`` (NaN in the tables, status
  ``FILTER_NO_MEASUREMENT``): the filter never fabricates a pose for a lost frame.
* Innovation gate: a measurement that disagrees with the prediction by more than the gate
  is not fused (``FILTER_REJECTED_OUTLIER``, output NaN for that frame).  Two consecutive
  rejections, a time gap > ``max_gap_s`` or a non-positive dt re-initialise the filter on
  the measurement (``FILTER_RESET``) so a genuine fast motion cannot lock the filter out.

Model
-----
Translation: per-axis constant-velocity Kalman filter (state p, v).
Rotation: error-state constant-angular-velocity filter in the tangent space of the
predicted orientation (state R, w); innovation ``log(R_pred^T R_meas)``.
Measurement noise grows with reprojection error and is larger for single-marker / optical
flow measurements, so strong multi-face solves dominate.
"""
from __future__ import annotations

import math
from typing import Any, Dict, Optional

import numpy as np

FILTER_LABEL = "DERIVED_CAUSAL_CV_SE3_FILTER"


def _so3_exp(phi: np.ndarray) -> np.ndarray:
    th = float(np.linalg.norm(phi))
    if th < 1e-12:
        K = _hat(phi)
        return np.eye(3) + K
    k = phi / th
    K = _hat(k)
    return np.eye(3) + math.sin(th) * K + (1.0 - math.cos(th)) * (K @ K)


def _so3_log(R: np.ndarray) -> np.ndarray:
    c = max(-1.0, min(1.0, (float(np.trace(R)) - 1.0) * 0.5))
    th = math.acos(c)
    if th < 1e-9:
        return np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) * 0.5
    if math.pi - th < 1e-6:
        # Near pi: use the symmetric part (axis from the largest diagonal entry).
        A = (R + np.eye(3)) * 0.5
        i = int(np.argmax(np.diag(A)))
        ax = A[:, i] / math.sqrt(max(A[i, i], 1e-12))
        return ax * th
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) * (0.5 / math.sin(th))
    return w * th


def _hat(v: np.ndarray) -> np.ndarray:
    return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])


def _project_so3(R: np.ndarray) -> np.ndarray:
    U, _, Vt = np.linalg.svd(R)
    Rn = U @ Vt
    if np.linalg.det(Rn) < 0:
        U[:, -1] *= -1.0
        Rn = U @ Vt
    return Rn


class _CV1D:
    """Constant-velocity Kalman filter for independent axes (vectorised over 3 axes)."""

    def __init__(self, q_acc: float) -> None:
        self.q = float(q_acc)  # white-acceleration spectral density
        self.x = np.zeros((3, 2))  # [pos, vel] per axis
        self.P = np.zeros((3, 2, 2))

    def init(self, z: np.ndarray, r_var: float, v_var: float) -> None:
        self.x[:, 0] = z
        self.x[:, 1] = 0.0
        self.P[:] = np.array([[r_var, 0.0], [0.0, v_var]])

    def predict(self, dt: float) -> np.ndarray:
        F = np.array([[1.0, dt], [0.0, 1.0]])
        Q = self.q * np.array([[dt ** 3 / 3.0, dt ** 2 / 2.0], [dt ** 2 / 2.0, dt]])
        self.x = self.x @ F.T
        self.P = F @ self.P @ F.T + Q
        return self.x[:, 0].copy()

    def update(self, innov: np.ndarray, r_var: float) -> None:
        S = self.P[:, 0, 0] + r_var
        Kg = self.P[:, :, 0] / S[:, None]
        self.x = self.x + Kg * innov[:, None]
        for i in range(3):
            k = Kg[i][:, None]
            self.P[i] = self.P[i] - k @ self.P[i][0:1, :]


class CausalSE3Filter:
    def __init__(
        self,
        # Defaults chosen on MVI_3368 (640 f) by minimum one-step-ahead prediction error of the tip
        # (causal, ground-truth-free criterion): grid 1e4..4e6 / 3..1000 -> 1e5 / 25.
        q_pos_mm_s2: float = 1.0e5,
        q_rot_rad_s2: float = 25.0,
        sigma_pos_mm: float = 2.0,
        sigma_rot_deg: float = 1.2,
        gate_pos_mm: float = 30.0,
        gate_rot_deg: float = 25.0,
        max_gap_s: float = 0.25,
    ) -> None:
        self.q_pos = float(q_pos_mm_s2)
        self.q_rot = float(q_rot_rad_s2)
        self.sigma_pos = float(sigma_pos_mm)
        self.sigma_rot = math.radians(float(sigma_rot_deg))
        self.gate_pos = float(gate_pos_mm)
        self.gate_rot = math.radians(float(gate_rot_deg))
        self.max_gap_s = float(max_gap_s)
        self.params = dict(q_pos_mm_s2=self.q_pos, q_rot_rad_s2=self.q_rot, sigma_pos_mm=self.sigma_pos,
                           sigma_rot_deg=float(sigma_rot_deg), gate_pos_mm=self.gate_pos, gate_rot_deg=float(gate_rot_deg),
                           max_gap_s=self.max_gap_s, label=FILTER_LABEL)
        self.reset()

    def reset(self) -> None:
        self.t: Optional[float] = None
        self.tr = _CV1D(self.q_pos)
        self.rot = _CV1D(self.q_rot)  # tangent-space error state [dphi, w] per axis
        self.R: Optional[np.ndarray] = None
        self.consecutive_rejects = 0
        self.updates = 0

    def predict(self, t_s: float) -> Optional[np.ndarray]:
        """Constant-velocity prediction at t_s WITHOUT changing the state (used as a pose prior)."""
        if self.t is None or self.R is None or self.updates < 3:
            return None
        dt = float(t_s) - self.t
        if not (1e-4 <= dt <= self.max_gap_s):
            return None
        T = np.eye(4)
        T[:3, :3] = _project_so3(self.R @ _so3_exp(self.rot.x[:, 1] * dt))
        T[:3, 3] = self.tr.x[:, 0] + self.tr.x[:, 1] * dt
        return T

    @staticmethod
    def _noise_scale(status: str, reproj_px: float) -> float:
        base = {"DIRECT_MULTI_MARKER": 1.0, "DIRECT_SINGLE_MARKER": 2.0, "OPTICAL_FLOW_PNP": 2.5}.get(status, 3.0)
        rp = reproj_px if (reproj_px is not None and math.isfinite(reproj_px)) else 3.0
        return base * max(1.0, rp / 2.5)

    def _init(self, T: np.ndarray, t_s: float, scale: float) -> None:
        self.t = float(t_s)
        self.R = _project_so3(T[:3, :3])
        self.tr.init(T[:3, 3].astype(float), (self.sigma_pos * scale) ** 2, 200.0 ** 2)
        self.rot.init(np.zeros(3), (self.sigma_rot * scale) ** 2, math.radians(180.0) ** 2)
        self.consecutive_rejects = 0
        self.updates = 1

    def step(self, t_s: float, T_meas: Optional[np.ndarray], status: str = "", reproj_px: float = math.nan) -> Dict[str, Any]:
        """Advance to time ``t_s``; fuse ``T_meas`` if given. Returns {'status', 'T', 'innov_mm', 'innov_deg'}."""
        out: Dict[str, Any] = {"status": "FILTER_NO_MEASUREMENT", "T": None, "innov_mm": math.nan, "innov_deg": math.nan}
        if T_meas is None or not np.isfinite(T_meas).all():
            # Keep state; a later frame decides reset by gap. No output for a frame without a measurement.
            return out
        scale = self._noise_scale(status, reproj_px)
        if self.t is None or self.R is None:
            self._init(T_meas, t_s, scale)
            out.update(status="FILTER_INIT", T=T_meas.copy())
            return out
        dt = float(t_s) - self.t
        if not (1e-4 <= dt <= self.max_gap_s):
            self._init(T_meas, t_s, scale)
            out.update(status="FILTER_RESET_GAP", T=T_meas.copy())
            return out
        # Predict
        p_pred = self.tr.predict(dt)
        self.rot.predict(dt)
        dphi = self.rot.x[:, 0].copy()
        R_pred = _project_so3(self.R @ _so3_exp(dphi))
        # re-centre rotation error state on R_pred
        self.R = R_pred
        self.rot.x[:, 0] = 0.0
        self.t = float(t_s)
        # Innovation
        z_p = T_meas[:3, 3].astype(float) - p_pred
        z_r = _so3_log(R_pred.T @ _project_so3(T_meas[:3, :3]))
        e_mm = float(np.linalg.norm(z_p))
        e_rad = float(np.linalg.norm(z_r))
        out["innov_mm"] = e_mm
        out["innov_deg"] = math.degrees(e_rad)
        if e_mm > self.gate_pos or e_rad > self.gate_rot:
            self.consecutive_rejects += 1
            if self.consecutive_rejects >= 2:
                self._init(T_meas, t_s, scale)
                out.update(status="FILTER_RESET_OUTLIER_STREAK", T=T_meas.copy())
                return out
            out["status"] = "FILTER_REJECTED_OUTLIER"
            return out
        self.consecutive_rejects = 0
        self.tr.update(z_p, (self.sigma_pos * scale) ** 2)
        self.rot.update(z_r, (self.sigma_rot * scale) ** 2)
        self.R = _project_so3(self.R @ _so3_exp(self.rot.x[:, 0]))
        self.rot.x[:, 0] = 0.0
        self.updates += 1
        T = np.eye(4)
        T[:3, :3] = self.R
        T[:3, 3] = self.tr.x[:, 0]
        out.update(status="FILTER_UPDATED", T=T)
        return out
