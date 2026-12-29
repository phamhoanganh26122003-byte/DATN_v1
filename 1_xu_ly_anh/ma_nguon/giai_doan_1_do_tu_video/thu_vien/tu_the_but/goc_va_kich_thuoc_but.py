"""Fixed Initial Pen Frame (B0) SE(3) transformation, forensic export, and visualization."""

from __future__ import annotations

import math
import os
from typing import Iterable, Optional

os.environ.setdefault("OPENCV_OPENCL_DEVICE", "disabled")
import cv2
import numpy as np


cv2.setNumThreads(1)

LOST_STATUSES = {"TRACKING_LOST", "SINGLE_MARKER_AMBIGUOUS", "LOST", "NONE", ""}
VALID_POSE_STATUSES = {"DIRECT_MULTI_MARKER", "DIRECT_SINGLE_MARKER", "OPTICAL_FLOW_PNP"}
TCP_LOCAL_MM = np.array([0.0, 0.0, -50.0], dtype=np.float64)
TIP_LOCAL_MM = np.array([0.0, 0.0, -88.0], dtype=np.float64)
BRISTLE_LENGTH_MM = 40.0


def normalize_quat(q: Iterable[float]) -> np.ndarray:
    arr = np.asarray(list(q), dtype=np.float64)
    n = float(np.linalg.norm(arr))
    if n <= 1e-12 or not np.all(np.isfinite(arr)):
        raise ValueError("Invalid quaternion for normalization")
    return arr / n


def quat_to_R(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    qx, qy, qz, qw = normalize_quat((qx, qy, qz, qw))
    return np.array(
        [
            [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw), 2.0 * (qx * qz + qy * qw)],
            [2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qx * qw)],
            [2.0 * (qx * qz - qy * qw), 2.0 * (qy * qz + qx * qw), 1.0 - 2.0 * (qx * qx + qy * qy)],
        ],
        dtype=np.float64,
    )


def R_to_quat(R: np.ndarray, ref_quat: Optional[np.ndarray] = None) -> np.ndarray:
    """Shepperd's method returning [qx, qy, qz, qw] with continuity if ref_quat given."""
    R = np.asarray(R, dtype=np.float64)
    tr = float(np.trace(R))
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        qw = 0.25 * s
        qx = (R[2, 1] - R[1, 2]) / s
        qy = (R[0, 2] - R[2, 0]) / s
        qz = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(max(1.0 + R[0, 0] - R[1, 1] - R[2, 2], 1e-15)) * 2.0
        qw = (R[2, 1] - R[1, 2]) / s
        qx = 0.25 * s
        qy = (R[0, 1] + R[1, 0]) / s
        qz = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(max(1.0 + R[1, 1] - R[0, 0] - R[2, 2], 1e-15)) * 2.0
        qw = (R[0, 2] - R[2, 0]) / s
        qx = (R[0, 1] + R[1, 0]) / s
        qy = 0.25 * s
        qz = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(max(1.0 + R[2, 2] - R[0, 0] - R[1, 1], 1e-15)) * 2.0
        qw = (R[1, 0] - R[0, 1]) / s
        qx = (R[0, 2] + R[2, 0]) / s
        qy = (R[1, 2] + R[2, 1]) / s
        qz = 0.25 * s
    q = normalize_quat((qx, qy, qz, qw))
    if ref_quat is not None and float(np.dot(q, ref_quat)) < 0.0:
        q = -q
    elif ref_quat is None and q[3] < 0.0:
        q = -q
    return q


def rpy_zyx_from_R(R: np.ndarray) -> tuple[float, float, float]:
    """Intrinsic ZYX (extrinsic XYZ: roll=X, pitch=Y, yaw=Z) in degrees."""
    from ma_nguon.dung_chung.chung import R_sang_rpy
    return tuple(R_sang_rpy(R, None))
