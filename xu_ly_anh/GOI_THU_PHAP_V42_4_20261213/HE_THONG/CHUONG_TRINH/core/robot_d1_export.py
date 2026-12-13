"""Export a writing trajectory as an Excel file that runs in E:\\datn\\.venv\\v2_1 (tinh_quy_dao.py -> Realtime ->
"Nhập quỹ đạo từ Excel" -> chay_quy_dao_chinh_xac.ino over COM).

Format accepted by v2_1 (read from tinh_quy_dao.py: doc_d1_realtime_excel / doc_quy_dao_excel)
-------------------------------------------------------------------------------------------
* first (active) sheet; one header row whose first cell starts with "x";
* columns A..G = x (mm), y (mm), z (mm), rx (độ), ry (độ), rz (độ), t (s) in the ROBOT BASE frame;
  orientation R = Rz(rz)·Ry(ry)·Rx(rx) about fixed axes; (180, 0, 0) = tool pointing straight down;
* no two consecutive rows with the same XYZ (realtime refuses zero-length steps); 2..30001 rows;
* t strictly increasing (needed by the "Xuất / Mô phỏng" reader; the Realtime reader ignores t and replays the path at a
  constant speed over the d1 time typed in its window, after resampling at the "Khoảng cách hai điểm d1 (mm)" step).
IK is left to v2_1 itself (its own DH table, joint limits, branch selection) so the joint angles always match the real
robot. Optionally this module runs v2_1's ik_lien_tuc read-only to check reachability before the file is handed over.

Two trajectories
----------------
PEN_MEASURED   : the measured pen (marker pose, SE(3)-RTS) replayed: the exported point is on the pen axis at
                 `point_offset_from_tcp_mm` below the ferrule (default 38 mm = nominal bristle tip), including the
                 measured pressing depth and the pen lifts between strokes; orientation = measured pen axis
                 (roll about the axis is dropped: round brush). Quintic smoothing (bounded deviation).
LETTER_PATH    : the letter centre-line from the ink (stroke_reconstruction letter path), pen vertical, strokes in
                 writing order (reveal time), lift `lift_mm` between strokes, pressing depth from the measured stroke
                 width (width -> depth scaled by the measured median pressing depth). Use it when the robot brush
                 differs from the human one.
Placement (paper -> robot base) is a declared ASSUMPTION until measured: letter centre at `letter_center_robot_mm`,
paper surface at `paper_z_robot_mm`, paper x axis rotated by `paper_yaw_deg`. Label PLACEMENT_ASSUMED_NOT_MEASURED.
"""
from __future__ import annotations

import csv
import json
import math
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

from .stroke_reconstruction import _quat_to_R, _read_csv, fit_quintic

ROBOT_FILE = "chay_quy_dao_robot.xlsx"     # the ONE robot file per letter (quintic, press/tilt/speed optimised)
HEADER = ["x (mm)", "y (mm)", "z (mm)", "rx (độ)", "ry (độ)", "rz (độ)", "t (s)"]
DEFAULTS: Dict[str, Any] = dict(
    letter_center_robot_mm=[400.0, 0.0], paper_z_robot_mm=0.0, z_offset_mm=0.0, paper_yaw_deg=0.0,
    paper_to_reading_deg=180.0,
    point_offset_from_tcp_mm=38.0, max_press_mm=30.0, z_press_cap_mm=8.0,
    max_tilt_deg=45.0,
    z_press_cap_status="PROVISIONAL_DEFAULT_SAFETY_CAP",
    dry_run=False, dry_run_z_offset_mm=30.0, workspace_check=True,
    lift_mm=25.0, join_mm=4.0,
    pre_contact_s=0.5, post_contact_s=0.5, min_step_mm=0.05, max_curve_dev_mm=0.5, sample_hz=60.0,
    v21_dir=str(Path(__file__).resolve().parents[2] / "ROBOT_V2_2"),      # gói THU_PHAP_ROBOT
    planner_dir=str(Path(__file__).resolve().parents[2] / "ROBOT_V2_2"),
    v41_xuat_chuan=False,
    use_v22_planner=True,
    v22_speed_scale=1.0, d1_step_mm=3.0, v21_step_mm=3.0, one_file_steps_mm=[3.0], letter_data_root=None,
    interp_method="QUINTIC_SMOOTHING", interp_tol_mm=0.5, export_all_interp=False,
    letter_height_mm=0.0, scale_z=True, min_press_mm=0.5,
    brush_hair_length_mm=40.0, ferrule_clearance_mm=12.0, brush_geometry_status="PROVISIONAL_NOT_MEASURED",
    paper_plane=dict(enabled=False, status="FLAT_ASSUMED_PROVISIONAL", a=0.0, b=0.0, c=0.0),
    ink_dip_enabled=False, ink_well_xy_mm=[300.0, -170.0], ink_well_z_mm=0.0,
    ink_dip_depth_mm=4.0, ink_dip_clear_z_mm=25.0, ink_max_stroke_mm_per_dip=500.0,
    ink_dip_status="PROVISIONAL_INK_WELL_NOT_MEASURED",
    small_tilt_vertical_bias=0.0,
    lock_true_video_angle=True,
    auto_shrink_user_height=False,
    firmware_max_segments=30000,  # V34: 30000 (firmware cũ mặc định) hoặc 55000 (firmware mới v34_55k); mỗi file <= (giới hạn - 1000)
    max_segments_per_file=29000,
    mixed_d1_z_safety=True,       # V33(3) Cách 2: chèn cục bộ 1,5 mm tại chỗ vượt Z (v2_2 d1=0) trước khi lùi cả file 2 mm
    compact_air_bridges=True,     # V33(3) Cách 4: cung bay trên không gọn/thẳng, an toàn >= 6 mm, SLERP đều
    compact_air_clearance_mm=6.8, # cao độ mục tiêu cung bay (mm) để sau nội suy d1=3 mm vẫn >= 6,0 mm mà không gắt Z khi hạ bút
    letter_travel_order="BOUSTROPHEDON",  # V33(3) Cách 5: đảo chiều dòng chẵn rút ngắn đường bay giữa dòng (giữ nguyên vị trí & thứ tự nét)
    press_scale=1.0,
    compose_line_gap_mm=15.0,
    denoise_aruco_tracking_glitches=True,
    stabilize_touchdown_lift_angles=True,
    touchdown_stable_window_mm=[1.5, 3.0],
)


def effective_max_press(cfg: Dict[str, Any]) -> float:
    """Effective safe press limit (mm): respects both max_press_mm and V26 z_press_cap_mm (default 8 mm PROVISIONAL)."""
    mp = float(cfg.get("max_press_mm", 30.0))
    cap = cfg.get("z_press_cap_mm", DEFAULTS["z_press_cap_mm"])
    if cap is not None and float(cap) > 0:
        return min(mp, float(cap))
    return mp


def effective_max_press_with_brush(cfg: Dict[str, Any], tilt_deg: float = 0.0) -> float:
    """V29 V6 (R5): press limit accounting for bristle hair length, ferrule clearance, and brush tilt angle:
    p_max(theta) = min(effective_max_press(cfg), max(0, brush_hair_length_mm * cos(theta) - ferrule_clearance_mm))."""
    base = effective_max_press(cfg)
    hair = cfg.get("brush_hair_length_mm")
    clear = cfg.get("ferrule_clearance_mm")
    if hair is not None and clear is not None and float(hair) > 0:
        geo_cap = max(0.0, float(hair) * math.cos(math.radians(abs(float(tilt_deg)))) - float(clear))
        return min(base, geo_cap)
    return base


def paper_plane_z_at(x: np.ndarray | float, y: np.ndarray | float, cfg: Dict[str, Any]) -> np.ndarray:
    """V29 V5 (R4): paper surface height z(x, y) in robot base frame.
    Uses 3-point calibrated plane z = a*x + b*y + c when enabled; otherwise constant paper_z_robot_mm."""
    x_arr = np.asarray(x, float)
    y_arr = np.asarray(y, float)
    plane = cfg.get("paper_plane") or {}
    if bool(plane.get("enabled", False)):
        return float(plane.get("a", 0.0)) * x_arr + float(plane.get("b", 0.0)) * y_arr + float(plane.get("c", 0.0))
    return np.full_like(x_arr, float(cfg.get("paper_z_robot_mm", 0.0)), dtype=float)


def paper_plane_dz(x: np.ndarray | float, y: np.ndarray | float, cfg: Dict[str, Any]) -> np.ndarray:
    """Incremental Z correction relative to nominal flat paper_z_robot_mm."""
    return paper_plane_z_at(x, y, cfg) - float(cfg.get("paper_z_robot_mm", 0.0))


def effective_z_offset_mm(cfg: Dict[str, Any]) -> float:
    """Total Z offset applied in robot frame (+ = higher). Adds dry_run_z_offset_mm (+30 mm) when dry_run is True."""
    off = float(cfg.get("z_offset_mm", 0.0))
    if bool(cfg.get("dry_run", False)):
        off += float(cfg.get("dry_run_z_offset_mm", 30.0))
    return off


def dry_run_filename(name: str, cfg: Dict[str, Any]) -> str:
    """Append _CHAY_KHO when dry_run is enabled and _x<speed> when v2_2 speed_scale < 1.0."""
    p = Path(name)
    stem = p.stem
    if bool(cfg.get("dry_run", False)) and "_CHAY_KHO" not in stem:
        stem = f"{stem}_CHAY_KHO"
    if cfg.get("use_v22_planner", True) is not False:
        sp = float(cfg.get("v22_speed_scale", 1.0))
        if sp < 0.999:
            tag = f"_x{sp:g}"
            if not stem.endswith(tag):
                stem = f"{stem}{tag}"
    return f"{stem}{p.suffix}"


def check_workspace_safety(
    data: np.ndarray,
    cfg: Dict[str, Any],
    T_robot_paper: Dict[str, Any],
    sheet_wh: Optional[Tuple[float, float]] = None,
    margin_mm: float = 0.0,
    strict_sheet_bounds: bool = True,
) -> Dict[str, Any]:
    """V26 P1 / V31 safety gate before writing any Excel:
    - Every value is finite.
    - Robot Z >= paper_z + effective_z_offset - z_press_cap (tolerance 0.05 mm) -> ALWAYS raises ValueError.
    - Sheet XY bounds: raises ValueError when strict_sheet_bounds=True; returns WORKSPACE_SHEET_OVERFLOW warning
      when strict_sheet_bounds=False (V31: user chose exact letter_height_mm > 0 that overflows A4)."""
    arr = np.asarray(data, float)
    if arr.ndim != 2 or arr.shape[1] < 6 or len(arr) < 2:
        raise ValueError("Dữ liệu quỹ đạo robot không hợp lệ (< 2 dòng hoặc thiếu cột XYZ/RPY)")
    if not np.isfinite(arr).all():
        raise ValueError("Quỹ đạo chứa giá trị NaN hoặc vô cực (không an toàn để xuất)")

    paper_z = float(cfg.get("paper_z_robot_mm", 0.0))
    z_off = effective_z_offset_mm(cfg)
    press_cap = effective_max_press(cfg)
    z_surf = paper_plane_z_at(arr[:, 0], arr[:, 1], cfg) + z_off
    z_floor_arr = z_surf - press_cap
    # Allow ink-dip travel & dip depth when ink_dip_enabled is explicitly ON
    dip_on = bool(cfg.get("ink_dip_enabled", False)) and bool(cfg.get("ink_well_xy_mm"))
    near_well = np.zeros(len(arr), dtype=bool)
    if dip_on:
        wx, wy = float(cfg["ink_well_xy_mm"][0]), float(cfg["ink_well_xy_mm"][1])
        wz = float(cfg.get("ink_well_z_mm", paper_z)) + z_off
        dip_d = max(float(cfg.get("ink_dip_depth_mm", 4.0)), 0.0)
        near_well = np.hypot(arr[:, 0] - wx, arr[:, 1] - wy) < 20.0
        z_floor_arr = np.where(near_well, min(float(z_floor_arr.min()), wz - dip_d - 0.5), z_floor_arr)

    z_min = float(arr[:, 2].min())
    z_max = float(arr[:, 2].max())
    z_floor = float(z_floor_arr.min())
    viol = arr[:, 2] < (z_floor_arr - 0.05)
    if viol.any():
        bad_idx = int(np.argmin(arr[:, 2] - z_floor_arr))
        raise ValueError(
            f"VƯỢT GIỚI HẠN ĐỘ ẤN AN TOÀN: dòng {bad_idx + 2} có z = {arr[bad_idx, 2]:.2f} mm < ngưỡng cho phép "
            f"{z_floor_arr[bad_idx]:.2f} mm (mặt giấy {z_surf[bad_idx]:.2f} − cap {press_cap:g} mm)"
        )

    xy_checked = False
    x_abs_max = y_abs_max = None
    sheet_overflow = False
    sheet_overflow_warning = None
    if sheet_wh is not None and T_robot_paper is not None:
        R = np.asarray(T_robot_paper["R"], float)
        t = np.asarray(T_robot_paper["t_mm"], float)
        P_sheet = (arr[:, :3] - t) @ R
        W, H = float(sheet_wh[0]), float(sheet_wh[1])
        # Allow points anywhere inside the physical sheet ([-W/2, W/2] x [-H/2, H/2], + 2 mm tolerance for air lead)
        lim_x = W / 2.0 + 2.0
        lim_y = H / 2.0 + 2.0
        # When ink_dip_enabled, air travel & dip rows heading to ink_well_xy_mm are checked in expanded bounding envelope
        check_mask = np.ones(len(arr), dtype=bool)
        if dip_on:
            # Exclude pen-up travel & dip points above paper or at the well from the strict A4 sheet box
            check_mask = (arr[:, 2] < z_surf - 0.01) & (~near_well)
        if check_mask.any():
            x_abs_max = float(np.abs(P_sheet[check_mask, 0]).max())
            y_abs_max = float(np.abs(P_sheet[check_mask, 1]).max())
            xy_checked = True
            if x_abs_max > lim_x or y_abs_max > lim_y:
                sub_idx = np.flatnonzero(check_mask)
                bad = int(sub_idx[int(np.argmax(np.maximum(np.abs(P_sheet[check_mask, 0]) - lim_x,
                                                           np.abs(P_sheet[check_mask, 1]) - lim_y)))])
                msg = (
                    f"VƯỢT VÙNG LÀM VIỆC TỜ GIẤY ({W:g}×{H:g} mm): dòng {bad + 2} tại "
                    f"({P_sheet[bad, 0]:.1f}, {P_sheet[bad, 1]:.1f}) mm vượt biên ±({W/2:.1f}, {H/2:.1f}) mm"
                )
                if strict_sheet_bounds:
                    raise ValueError(msg)
                sheet_overflow = True
                sheet_overflow_warning = msg
        else:
            x_abs_max = y_abs_max = 0.0
            xy_checked = True

    return dict(
        status="WORKSPACE_SHEET_OVERFLOW" if sheet_overflow else "WORKSPACE_OK",
        sheet_overflow=sheet_overflow,
        sheet_overflow_warning=sheet_overflow_warning,
        dry_run=bool(cfg.get("dry_run", False)),
        z_press_cap_mm=press_cap,
        z_press_cap_status=cfg.get("z_press_cap_status", "PROVISIONAL_DEFAULT_SAFETY_CAP"),
        effective_z_offset_mm=z_off,
        z_floor_mm=round(z_floor, 3),
        z_min_mm=round(z_min, 3),
        z_max_mm=round(z_max, 3),
        xy_checked=xy_checked,
        sheet_xy_abs_max_mm=[round(x_abs_max, 2), round(y_abs_max, 2)] if xy_checked else None,
    )


# ------------------------------------------------------------------ geometry helpers
def rpy_to_R(rx: float, ry: float, rz: float) -> np.ndarray:
    """Degrees, fixed axes, R = Rz·Ry·Rx (same as v2_1 dh_nghich.rpy_sang_R)."""
    rx, ry, rz = np.radians([rx, ry, rz])
    cx, sx, cy, sy, cz, sz = np.cos(rx), np.sin(rx), np.cos(ry), np.sin(ry), np.cos(rz), np.sin(rz)
    return np.array([[cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx],
                     [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx],
                     [-sy, cy * sx, cy * cx]])


def R_to_rpy(R: np.ndarray) -> Tuple[float, float, float]:
    """Inverse of rpy_to_R (same branch rules as v2_1 dh_thuan.R_sang_rpy), degrees."""
    h = math.hypot(R[0, 0], R[1, 0])
    ry = math.atan2(-R[2, 0], h)
    if h < 1e-9:
        rx, rz = 0.0, math.atan2(-R[0, 1], R[1, 1])
    else:
        rx, rz = math.atan2(R[2, 1], R[2, 2]), math.atan2(R[1, 0], R[0, 0])
    return tuple(math.degrees(math.pi if v < -math.pi + 1e-6 else v) for v in (rx, ry, rz))


R_DOWN = rpy_to_R(180.0, 0.0, 0.0)  # default tool frame of v2_1: z_tool = -z_base


def tool_R_for_axis(d: np.ndarray) -> np.ndarray:
    """Tool orientation whose z axis is the pen direction d (unit, pointing to the tip), obtained by the minimal
    rotation of the default straight-down frame (keeps wrist roll continuous, no q6 spin)."""
    z0 = R_DOWN[:, 2]
    d = np.asarray(d, float) / np.linalg.norm(d)
    v = np.cross(z0, d)
    s, c = np.linalg.norm(v), float(np.dot(z0, d))
    if s < 1e-12:
        return R_DOWN.copy()
    vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    Rm = np.eye(3) + vx + vx @ vx * ((1 - c) / (s * s))
    return Rm @ R_DOWN


def paper_to_robot(cfg: Dict[str, Any], center_xy: np.ndarray, frame: str = "paper") -> Tuple[np.ndarray, np.ndarray]:
    """Points -> robot base (z up).

    frame="paper"  : sheet frame of the video (x = image TL->TR, y = TL->BL, z into the table). The camera faces the
                     writer, so the text as the writer reads it is this frame turned by `paper_to_reading_deg`
                     (default 180 deg).
    frame="reading": text frame as read (x = reading direction, y = down the text).
    The robot writes like the person did: text top points away from the base (+x), reading direction = robot -y
    (left->right seen from the robot), then everything is turned by `paper_yaw_deg` about robot z. The text centre
    goes to `letter_center_robot_mm`, the paper surface to z = `paper_z_robot_mm` (0 = table top)."""
    yaw = math.radians(float(cfg["paper_yaw_deg"]))
    Rz = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
    Rw = np.array([[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])     # reading frame -> robot
    Rr = np.eye(3)
    if frame == "paper":
        a = math.radians(float(cfg.get("paper_to_reading_deg", 180.0)))
        Rr = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
    R = Rz @ Rw @ Rr
    cx, cy = cfg["letter_center_robot_mm"]
    t = np.array([cx, cy, float(cfg["paper_z_robot_mm"])]) - R @ np.array([center_xy[0], center_xy[1], 0.0])
    return R, t


def paper_to_reading(cfg: Dict[str, Any]) -> np.ndarray:
    a = math.radians(float(cfg.get("paper_to_reading_deg", 180.0)))
    return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])


# ------------------------------------------------------------------ trajectories (paper frame)
def _load_run(rd: Path) -> Dict[str, Any]:
    sm = json.loads((rd / "stroke_reconstruction" / "stroke_manifest.json").read_text("utf-8"))
    Tcp = np.asarray(sm["paper_plane"]["T_cam_paper"], float)
    mech = json.loads((rd / "configs" / "mechanical_geometry.json").read_text("utf-8-sig"))
    pose_p = rd / "se3_refined" / "trajectory_se3_rts.csv"
    tf_p = rd / "trajectory_final.csv"
    poses = {}
    for r in _read_csv(pose_p if pose_p.is_file() else tf_p):
        try:
            v = [float(r[k]) for k in ("x_mm", "y_mm", "z_mm", "qx", "qy", "qz", "qw")]
        except (TypeError, ValueError):
            continue
        if all(math.isfinite(x) for x in v):
            poses[int(r["frame_id"])] = (float(r["timestamp_s"]), _quat_to_R(*v[3:]), np.array(v[:3]))
    pose_quality: Dict[int, Dict[str, Any]] = {}
    if tf_p.is_file():
        for r in _read_csv(tf_p):
            try:
                fid = int(r["frame_id"])
            except (TypeError, ValueError):
                continue
            try:
                rp = float(r.get("reprojection_error_px", "nan"))
            except (TypeError, ValueError):
                rp = math.nan
            pose_quality[fid] = dict(
                pose_status=str(r.get("pose_status", "")),
                reproj_px=rp,
                dual_ambiguous=(str(r.get("dual_ambiguous", "")).lower() == "true"),
                used_marker_ids=str(r.get("used_marker_ids", "")),
            )
    pen = _read_csv(rd / "stroke_reconstruction" / "pen_trajectory_on_paper.csv")
    letter = _read_csv(rd / "stroke_reconstruction" / "letter_path_quintic.csv")
    # complete top-down ink (stroke_reconstruction step 5) when present, else the image-space ink centre-line
    ink_td = rd / "stroke_reconstruction" / "ink_centerline_topdown_mm.csv"
    ink_p = rd / "stroke_reconstruction" / "ink_centerline_mm.csv"
    ink, ink_source = [], "NONE"
    if ink_td.is_file():
        ink, ink_source = _read_csv(ink_td), "TOPDOWN_SHEET_INK"
    if not ink and ink_p.is_file():
        ink, ink_source = _read_csv(ink_p), "IMAGE_SPACE_INK"
    mask = None
    mp = rd / "stroke_reconstruction" / "ink_mask_topdown_4px_per_mm.png"
    if mp.is_file():
        import cv2
        mask = cv2.imdecode(np.fromfile(str(mp), np.uint8), cv2.IMREAD_GRAYSCALE)
    return dict(Tcp=Tcp, mech=mech, poses=poses, pose_quality=pose_quality, pen=pen, letter=letter, ink=ink,
                ink_source=ink_source, ink_mask=mask, stroke_manifest=sm, run_dir=str(rd))


def pen_measured_paper(D: Dict[str, Any], cfg: Dict[str, Any]) -> Dict[str, Any]:
    Tcp = D["Tcp"]
    Rcp, tcp = Tcp[:3, :3], Tcp[:3, 3]
    tcp_local = np.asarray(D["mech"].get("tcp_rigid_offset", [0, 0, -50]), float)
    tip_local = np.asarray(D["mech"].get("nominal_tip_offset", [0, 0, -88]), float)
    ax_local = (tip_local - tcp_local) / np.linalg.norm(tip_local - tcp_local)
    pt_local = tcp_local + ax_local * float(cfg["point_offset_from_tcp_mm"])
    contact_t = [float(r["timestamp_s"]) for r in D["pen"] if r.get("contact") == "True"]
    if not contact_t:
        raise RuntimeError("Không có frame tiếp xúc trong pen_trajectory_on_paper.csv")
    t0, t1 = min(contact_t) - float(cfg["pre_contact_s"]), max(contact_t) + float(cfg["post_contact_s"])
    fids = sorted(f for f, (t, _, _) in D["poses"].items() if t0 <= t <= t1)
    ts, P, A = [], [], []
    for f in fids:
        t, R, tr = D["poses"][f]
        Rp = Rcp.T @ R
        tp = Rcp.T @ (tr - tcp)
        ts.append(t)
        P.append(Rp @ pt_local + tp)
        A.append(Rp @ ax_local)
    ts, P, A = np.array(ts), np.array(P), np.array(A)
    # clamp pressing depth (paper z is +into the table)
    press = np.clip(P[:, 2], None, float(cfg["max_press_mm"]))
    clamped = int((P[:, 2] > float(cfg["max_press_mm"])).sum())
    P[:, 2] = press
    # quintic smoothing over gap-free spans (gap > 3 frames splits; the robot joins spans with a straight move)
    dt = np.median(np.diff(ts)) if len(ts) > 1 else 1 / 30
    cuts = np.flatnonzero(np.diff(ts) > 3.5 * dt) + 1
    # isolated pose spikes (typically the first frame after the marker block is re-acquired): a sample whose pen
    # point is far from the running median of its span neighbours is dropped before smoothing
    drop = np.zeros(len(ts), bool)
    for span in np.split(np.arange(len(ts)), cuts):
        if len(span) < 5:
            continue
        Ps = P[span]
        for j in range(len(span)):
            lo, hi = max(0, j - 3), min(len(span), j + 4)
            nb = np.delete(np.arange(lo, hi), j - lo)
            if np.linalg.norm(Ps[j] - np.median(Ps[nb], axis=0)) > float(cfg.get("spike_reject_mm", 8.0)):
                drop[span[j]] = True
    spikes = int(drop.sum())
    if spikes:
        ts, P, A = ts[~drop], P[~drop], A[~drop]
        cuts = np.flatnonzero(np.diff(ts) > 3.5 * dt) + 1
    pieces = []
    for span in np.split(np.arange(len(ts)), cuts):
        if len(span) < 8:
            pieces.append((ts[span], P[span], A[span]))
            continue
        n_out = max(int((ts[span[-1]] - ts[span[0]]) * float(cfg["sample_hz"])), len(span))
        fit = fit_quintic(ts[span], P[span], max_dev_mm=float(cfg["max_curve_dev_mm"]), n_out=n_out)
        fa = fit_quintic(ts[span], A[span], max_dev_mm=0.02, n_out=n_out, min_sigma_mm=0.002)
        if fit is None or fa is None:
            pieces.append((ts[span], P[span], A[span]))
            continue
        pieces.append((np.asarray(fit["t"]), np.asarray(fit["X"]), np.asarray(fa["X"]) / np.linalg.norm(fa["X"], axis=1, keepdims=True)))
    # Tracking gaps between spans: the pose is unknown there. Bridge with a smooth (C1, minimum-jerk timing) move in
    # position and a great-circle move of the pen axis, sampled at sample_hz over the real gap duration, so the
    # robot never gets a one-row jump of tens of mm / tens of degrees (that is what v2_1 flags as a branch jump).
    out_t, out_P, out_A = list(pieces[0][0]), list(pieces[0][1]), list(pieces[0][2])
    gaps = []
    hz = float(cfg["sample_hz"])
    vspans = D.get("_spans")
    if vspans is None:
        vspans = D["_spans"] = pen_down_spans(D)

    def in_span(t):
        for sp in vspans:
            if sp["t0"] - 0.05 <= t <= sp["t1"] + 0.05:
                return sp["span"]
        return None

    safe = -abs(float(cfg["lift_mm"]))
    for tN, PN, AN in pieces[1:]:
        ta, pa, aa = out_t[-1], np.asarray(out_P[-1]), np.asarray(out_A[-1])
        tb, pb, ab = float(tN[0]), PN[0], AN[0]
        n = int(math.floor((tb - ta) * hz))
        ang = math.degrees(math.acos(float(np.clip(np.dot(aa, ab), -1, 1))))
        sa_, sb_ = in_span(ta), in_span(tb)
        # the video says the brush was lifted in this gap (the two ends belong to different pen-down strokes):
        # bridge THROUGH the air (up, across, down) so the robot never drags the brush over the paper
        lifted = sa_ is not None and sb_ is not None and sa_ != sb_
        gaps.append(dict(t0_s=round(ta, 4), t1_s=round(tb, 4), dist_mm=round(float(np.linalg.norm(pb - pa)), 2),
                         axis_change_deg=round(ang, 2), rows_inserted=max(n - 1, 0),
                         both_ends_on_paper=bool(pa[2] > -1.0 and pb[2] > -1.0),
                         video_pen_lift=bool(lifted), stroke_before=sa_, stroke_after=sb_))
        on_a, on_b = pa[2] > -1.0, pb[2] > -1.0
        xy_far = float(np.linalg.norm(pb[:2] - pa[:2])) > 2.0
        if lifted or (xy_far and on_a != on_b):
            # leave / reach the paper vertically: never slide the pressed brush sideways into an unknown pose
            legs = []
            cur = pa
            if on_a:
                up0 = np.array([pa[0], pa[1], safe])
                legs.append((cur, up0))
                cur = up0
            if on_b:
                up1 = np.array([pb[0], pb[1], safe])
                legs.append((cur, up1))
                cur = up1
            legs.append((cur, pb))
            legs = [(a_, b_) for a_, b_ in legs if np.linalg.norm(b_ - a_) > 1e-6]
            Ls = np.array([np.linalg.norm(b_ - a_) for a_, b_ in legs])
            tl = (tb - ta) * Ls / max(Ls.sum(), 1e-9)
            t_cur = ta
            done = 0.0
            for (a_, b_), L, dt in zip(legs, Ls, tl):
                m = max(int(math.floor(dt * hz)), 2 if L > 1e-6 else 0)
                for k in range(1, m + 1):
                    u = k / m
                    s_ = u * u * u * (10 - 15 * u + 6 * u * u)
                    if k == m and (b_ is pb):
                        break                                     # pb itself comes with the next piece
                    out_t.append(t_cur + u * dt)
                    out_P.append(a_ + s_ * (b_ - a_))
                    out_A.append(_slerp_unit(aa, ab, (done + s_ * L) / max(Ls.sum(), 1e-9)))
                t_cur += dt
                done += L
        else:
            for k in range(1, n):
                u = k / n
                s_ = u * u * u * (10 - 15 * u + 6 * u * u)          # minimum-jerk profile
                out_t.append(ta + u * (tb - ta))
                out_P.append(pa + s_ * (pb - pa))
                out_A.append(_slerp_unit(aa, ab, s_))
        out_t += list(tN); out_P += list(PN); out_A += list(AN)
    return dict(t=np.array(out_t), P=np.array(out_P), A=np.array(out_A), press_clamped_frames=clamped,
                spans=len(cuts) + 1, tracking_gaps_bridged=gaps, pose_spikes_dropped=spikes,
                source="SE3_RTS_POSE_QUINTIC" + ("_GAPS_BRIDGED_MIN_JERK" if gaps else ""))


def _slerp_unit(a: np.ndarray, b: np.ndarray, s: float) -> np.ndarray:
    a = np.asarray(a, float) / np.linalg.norm(a)
    b = np.asarray(b, float) / np.linalg.norm(b)
    om = math.acos(float(np.clip(np.dot(a, b), -1.0, 1.0)))
    if om < 1e-9:
        return a.copy()
    v = (math.sin((1 - s) * om) * a + math.sin(s * om) * b) / math.sin(om)
    return v / np.linalg.norm(v)


def pen_down_spans(D: Dict[str, Any], min_air_frames: int = 3, max_glitch_frames: int = 8,
                   max_ink_bridge_frames: int = 25) -> List[Dict[str, Any]]:
    """Pen-down intervals read from the video (measured pose of the brush), i.e. the real strokes of the letter.

    Frame states (stroke_reconstruction): CONTACT / NEAR_PAPER = bristle tip within reach of the paper (pen down),
    AIR = clearly above (pen up), NO_POSE = marker not tracked. A run of >= `min_air_frames` AIR frames is a lift.
    A NO_POSE gap between two pen-down frames is a tracking glitch while writing (no lift) if:
      - it is short (<= `max_glitch_frames`) and not touching an AIR frame on either side, OR
      - V33(3): it is a pure NO_POSE gap (0 AIR frames, <= `max_ink_bridge_frames`) where BOTH border frames
        are firmly pressed on paper (nominal_tip_height_mm <= -5.0 mm) AND both border contact points belong
        to the EXACT SAME connected ink component of the top-down ink mask (proving continuous writing across
        brief ArUco occlusion, e.g. Ư horn f664..f677)."""
    rows = sorted(D.get("pen") or [], key=lambda r: int(r["frame_id"]))
    st = []
    for r in rows:
        s_ = r.get("pen_state") or "NO_POSE"
        st.append("D" if s_ in ("CONTACT", "NEAR_PAPER") else ("A" if s_ == "AIR" else "?"))
    ink_cc = None
    if D.get("ink_mask") is not None:
        try:
            import cv2
            _, ink_cc = cv2.connectedComponents((np.asarray(D["ink_mask"]) > 0).astype(np.uint8))
        except Exception:
            ink_cc = None

    def _same_firm_ink_stroke(idx_prev: int, idx_next: int) -> bool:
        if ink_cc is None or idx_prev < 0 or idx_next >= len(rows):
            return False
        r0, r1 = rows[idx_prev], rows[idx_next]
        try:
            h0 = float(r0.get("nominal_tip_height_mm"))
            h1 = float(r1.get("nominal_tip_height_mm"))
        except Exception:
            return False
        if not (math.isfinite(h0) and math.isfinite(h1) and h0 <= -5.0 and h1 <= -5.0):
            return False
        def _pt(r):
            for kx, ky in (("footprint_x_paper_mm", "footprint_y_paper_mm"), ("axis_x_paper_mm", "axis_y_paper_mm")):
                if r.get(kx) not in ("", None) and r.get(ky) not in ("", None):
                    return float(r[kx]), float(r[ky])
            return None
        p0, p1 = _pt(r0), _pt(r1)
        if p0 is None or p1 is None:
            return False
        def _cc_id(p):
            cx, cy = int(round(p[0] * 4.0)), int(round(p[1] * 4.0))
            sub = ink_cc[max(0, cy - 20):cy + 21, max(0, cx - 20):cx + 21]
            vals = sub[sub > 0]
            return int(np.bincount(vals).argmax()) if len(vals) else 0
        c0, c1 = _cc_id(p0), _cc_id(p1)
        return c0 > 0 and c0 == c1

    n = len(st)
    spans: List[List[int]] = []
    cur: Optional[List[int]] = None
    i = 0
    while i < n:
        if st[i] == "D":
            if cur is None:
                cur = [i, i]
            cur[1] = i
            i += 1
            continue
        j = i
        while j < n and st[j] == st[i]:
            j += 1
        run = st[i]
        if cur is not None:
            nxt_down = j < n and st[j] == "D"
            if run == "?" and nxt_down and ((j - i) <= max_glitch_frames or ((j - i) <= max_ink_bridge_frames and _same_firm_ink_stroke(i - 1, j))):
                i = j                              # glitch inside a stroke: keep the pen down
                continue
            if run == "A" and (j - i) < min_air_frames and nxt_down:
                i = j                              # 1-2 noisy AIR frames inside a stroke
                continue
            spans.append(cur)
            cur = None
        i = j
    if cur is not None:
        spans.append(cur)
    out = []
    for k, (a, b) in enumerate(spans):
        if b - a < 2:
            continue
        out.append(dict(span=len(out) + 1, f0=int(rows[a]["frame_id"]), f1=int(rows[b]["frame_id"]),
                        t0=float(rows[a]["timestamp_s"]), t1=float(rows[b]["timestamp_s"])))
    return out


def _span_of_time(spans: List[Dict[str, Any]], t: float) -> int:
    for sp in spans:
        if sp["t0"] - 0.05 <= t <= sp["t1"] + 0.05:
            return sp["span"]
    if not spans or not math.isfinite(t):
        return 0
    # between strokes: the stroke that started last before t (the ink appears while/after it is written)
    before = [sp for sp in spans if sp["t0"] <= t]
    return (before[-1] if before else spans[0])["span"]


def _pen_contact_points(D: Dict[str, Any]) -> np.ndarray:
    """(t, x, y) of the measured brush on the paper while the pen is DOWN (inside a video pen-down span):
    footprint if derived, else the pen-axis hit."""
    spans = D.get("_spans")
    if spans is None:
        spans = D["_spans"] = pen_down_spans(D)
    down = set()
    for sp in spans:
        down.update(range(sp["f0"], sp["f1"] + 1))
    out = []
    for r in D.get("pen") or []:
        if int(r["frame_id"]) not in down or r.get("pen_state") not in ("CONTACT", "NEAR_PAPER"):
            continue
        for kx, ky in (("footprint_x_paper_mm", "footprint_y_paper_mm"), ("axis_x_paper_mm", "axis_y_paper_mm")):
            if r.get(kx) not in ("", None) and r.get(ky) not in ("", None):
                out.append((float(r["timestamp_s"]), float(r[kx]), float(r[ky])))
                break
    return np.array(out) if out else np.zeros((0, 3))


def _ink_strokes(D: Dict[str, Any], match_mm: float = 6.0, bin_mm: float = 2.0) -> Dict[int, Dict[str, np.ndarray]]:
    """Ink centre-line pieces (paper mm) in WRITING direction and with a writing-order key.

    Direction and order come from the measured pen: every contact sample of the brush is matched to the nearest
    ink point (<= match_mm); along each piece the FIRST time each `bin_mm` of arc was touched is taken (a later
    retrace does not count); the piece runs in the direction in which those first touches get later, and pieces
    are ordered by their first touch. Pieces the pen was never matched to (tracking lost) fall back to the ink
    reveal time. `dir_source` records which rule set each piece."""
    from scipy.spatial import cKDTree
    out: Dict[int, Dict[str, List[float]]] = {}
    for r in D.get("ink") or []:
        try:
            x, y = float(r["x_paper_mm"]), float(r["y_paper_mm"])
        except (TypeError, ValueError):
            continue
        d = out.setdefault(int(r["stroke_id"]), dict(xy=[], w=[], rf=[]))
        d["xy"].append([x, y])
        d["w"].append(float(r["stroke_width_mm"]) if r.get("stroke_width_mm") not in ("", None) else math.nan)
        d["rf"].append(float(r["reveal_frame_id"]) if r.get("reveal_frame_id") not in ("", None) else math.nan)
    pieces = {sid: dict(xy=np.array(d["xy"]), w=np.array(d["w"]), rf=np.array(d["rf"])) for sid, d in out.items() if len(d["xy"]) >= 2}
    if not pieces:
        return {}
    pc = _pen_contact_points(D)
    ids = np.concatenate([np.full(len(v["xy"]), sid) for sid, v in pieces.items()])
    idx = np.concatenate([np.arange(len(v["xy"])) for v in pieces.values()])
    allxy = np.vstack([v["xy"] for v in pieces.values()])
    first_touch: Dict[int, Dict[int, Any]] = {sid: {} for sid in pieces}
    all_touch: Dict[int, List[Any]] = {}
    interior_t: Dict[int, float] = {}
    if len(pc):
        dist, j = cKDTree(allxy).query(pc[:, 1:])
        for (t, _, _), dd, jj in zip(pc, dist, j):
            if dd > match_mm:
                continue
            sid, k = int(ids[jj]), int(idx[jj])
            xy = pieces[sid]["xy"]
            if "arc" not in pieces[sid]:
                pieces[sid]["arc"] = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
            L = float(pieces[sid]["arc"][-1])
            a_k = float(pieces[sid]["arc"][k])
            em = min(match_mm, 0.2 * L) if L >= 12.0 else 0.0
            if em <= a_k <= L - em:
                interior_t[sid] = min(interior_t.get(sid, math.inf), t)
            bw = max(0.5, min(bin_mm, L / 5.0))
            b = int(pieces[sid]["arc"][k] // bw)
            first_touch[sid].setdefault(b, (t, float(pieces[sid]["arc"][k])))
            all_touch.setdefault(sid, []).append((t, float(pieces[sid]["arc"][k])))
    res: Dict[int, Dict[str, np.ndarray]] = {}
    for sid, v in pieces.items():
        xy, w, rf = v["xy"], v["w"], v["rf"]
        ft = first_touch[sid]
        L = float(np.sum(np.linalg.norm(np.diff(xy, axis=0), axis=1)))
        bw = max(0.5, min(bin_mm, L / 5.0))
        covered = len(ft) * bw / max(L, bw)
        rev = False
        src = "INK_REVEAL_TIME"
        order_t = math.nan
        if ft:
            ta = np.array(sorted(ft.values()))            # (time, arc) of first touches, in time order
            # order key: first touch away from the piece ends (at a junction the brush may be writing the
            # neighbouring piece); direction: all first touches (a neighbour's touches sit at one arc, no vote)
            order_t = float(interior_t.get(sid, ta[0, 0]))
            # local motion along the piece: consecutive first touches close in time and in arc (a closed loop's
            # start/end seam or a second visit far away does not vote)
            da = np.diff(ta[:, 1])
            dt = np.diff(ta[:, 0])
            ok = (np.abs(da) <= 8.0) & (dt <= 0.5)
            vote = float(np.sum(da[ok]))
            if ok.sum() >= 2 and abs(vote) >= max(0.5 * bw, 0.15 * covered * L):
                rev = vote < 0
                src = "PEN_FIRST_TOUCH"
        if src == "INK_REVEAL_TIME" and len(all_touch.get(sid, [])) >= 3:
            ta = np.array(sorted(all_touch[sid]))
            da, dt = np.diff(ta[:, 1]), np.diff(ta[:, 0])
            ok = (np.abs(da) <= 8.0) & (dt <= 0.5)
            vote = float(np.sum(da[ok]))
            if ok.sum() >= 2 and abs(vote) >= 1.0:
                rev = vote < 0
                src = "PEN_ALL_TOUCHES"
        if src == "INK_REVEAL_TIME":
            m = max(2, len(rf) // 5)
            a = np.nanmedian(rf[:m]) if np.isfinite(rf[:m]).any() else math.nan
            b = np.nanmedian(rf[-m:]) if np.isfinite(rf[-m:]).any() else math.nan
            rev = bool(math.isfinite(a) and math.isfinite(b) and b < a)
        if rev:
            xy, w, rf = xy[::-1], w[::-1], rf[::-1]
        res[sid] = dict(xy=xy, w=w, rf=rf, first_touch_s=order_t, dir_source=src, pen_coverage=round(min(covered, 1.0), 3))
    # writing order: by first pen touch; pieces never touched are slotted by their ink reveal time, converted to
    # seconds with the frame rate implied by the touched pieces (fallback 30 fps)
    rows = D.get("pen") or []
    fps = 30.0
    if len(rows) > 10:
        f = np.array([int(r["frame_id"]) for r in rows], float)
        t = np.array([float(r["timestamp_s"]) for r in rows])
        if np.ptp(t) > 0:
            fps = float(np.ptp(f) / np.ptp(t))
    spans = D.get("_spans")
    if spans is None:
        spans = D["_spans"] = pen_down_spans(D)
    span_pts: Dict[int, np.ndarray] = {}
    if len(pc):
        for sp in spans:
            m = (pc[:, 0] >= sp["t0"] - 0.05) & (pc[:, 0] <= sp["t1"] + 0.05)
            if m.any():
                span_pts[sp["span"]] = pc[m, 1:]
    for v in res.values():
        if v["dir_source"] in ("PEN_FIRST_TOUCH", "PEN_ALL_TOUCHES") and math.isfinite(v["first_touch_s"]):
            v["pen_down_span"] = _span_of_time(spans, v["first_touch_s"])
            v["span_source"] = "PEN_TOUCH_TIME"
            continue
        # not followed by the tracked brush: the stroke whose brush path passed closest to this ink
        best, best_d = 0, math.inf
        for sp_id, pts in span_pts.items():
            d = float(np.median(cKDTree(pts).query(v["xy"])[0]))
            if d < best_d:
                best, best_d = sp_id, d
        if best and best_d <= 15.0:
            v["pen_down_span"], v["span_source"] = best, "NEAREST_BRUSH_PATH"
        else:
            if not math.isfinite(v["first_touch_s"]) and np.isfinite(v["rf"]).any():
                v["first_touch_s"] = float(np.nanmin(v["rf"])) / fps
            v["pen_down_span"], v["span_source"] = _span_of_time(spans, v["first_touch_s"]), "INK_REVEAL_TIME"
        if not math.isfinite(v["first_touch_s"]) and np.isfinite(v["rf"]).any():
            v["first_touch_s"] = float(np.nanmin(v["rf"])) / fps
    return res


def _segment_on_ink(mask: Optional[np.ndarray], a: np.ndarray, b: np.ndarray, ppm: float = 4.0, frac: float = 0.85) -> bool:
    if mask is None:
        return False
    n = max(int(np.linalg.norm(b - a) * ppm), 2)
    uv = np.round(np.linspace(a, b, n) * ppm).astype(int)
    h, w = mask.shape
    ok = (uv[:, 0] >= 0) & (uv[:, 0] < w) & (uv[:, 1] >= 0) & (uv[:, 1] < h)
    if not ok.all():
        return False
    return float(np.mean(mask[uv[:, 1], uv[:, 0]] > 127)) >= frac


class _InkWalker:
    """Shortest walk ALONG the ink between two points of the letter (pieces + junction links <= junction_mm).
    Used to join pieces written in one pen-down without lifting, the way the brush moved."""

    def __init__(self, pts: Dict[int, np.ndarray], junction_mm: float = 6.0, max_detour: float = 2.5, slack_mm: float = 15.0):
        self.pts = pts
        self.jmm, self.max_detour, self.slack = junction_mm, max_detour, slack_mm
        self.ends = []                                  # node -> (sid, 0|1)
        for sid in pts:
            self.ends += [(sid, 0), (sid, 1)]
        self.xy = np.array([pts[s][0 if e == 0 else -1, :2] for s, e in self.ends])

    def _len(self, sid):
        p = self.pts[sid][:, :2]
        return float(np.sum(np.linalg.norm(np.diff(p, axis=0), axis=1)))

    def walk(self, a: np.ndarray, b: np.ndarray) -> Optional[np.ndarray]:
        import heapq
        straight = float(np.linalg.norm(b - a))
        n = len(self.ends)
        sa = [i for i in range(n) if np.linalg.norm(self.xy[i] - a) <= self.jmm]
        sb = {i for i in range(n) if np.linalg.norm(self.xy[i] - b) <= self.jmm}
        if not sa or not sb:
            return None
        dist = {i: float(np.linalg.norm(self.xy[i] - a)) for i in sa}
        prev: Dict[int, Any] = {}
        pq = [(d, i) for i, d in dist.items()]
        heapq.heapify(pq)
        done = set()
        while pq:
            d, i = heapq.heappop(pq)
            if i in done:
                continue
            done.add(i)
            if i in sb:
                # rebuild
                seq = []
                k = i
                while k in prev:
                    k0, how = prev[k]
                    seq.append(how)
                    k = k0
                seq.reverse()
                out = [np.r_[a, self.pts[self.ends[i][0]][0, 2]]]
                for how in seq:
                    if how[0] == "piece":
                        p = self.pts[how[1]]
                        out += list(p if how[2] else p[::-1])
                total = d + float(np.linalg.norm(self.xy[i] - b))
                if total > self.max_detour * straight + self.slack:
                    return None
                return np.array(out[1:]) if len(out) > 1 else np.zeros((0, 3))
            sid, e = self.ends[i]
            j = self.ends.index((sid, 1 - e))           # along the piece
            nd = d + self._len(sid)
            if nd < dist.get(j, math.inf):
                dist[j] = nd
                prev[j] = (i, ("piece", sid, e == 0))
                heapq.heappush(pq, (nd, j))
            for k in range(n):                          # junction links
                if k == i or k == j:
                    continue
                dl = float(np.linalg.norm(self.xy[k] - self.xy[i]))
                if dl <= self.jmm and d + dl < dist.get(k, math.inf):
                    dist[k] = d + dl
                    prev[k] = (i, ("link",))
                    heapq.heappush(pq, (d + dl, k))
        return None


def letter_curves(D: Dict[str, Any], cfg: Dict[str, Any]) -> Dict[str, Any]:
    """Interpolate every stroke with every method (or the configured one); rank; return the comparison."""
    from .curve_interp import METHODS, interpolate_letter, rank_methods
    strokes = _ink_strokes(D)
    if not strokes:
        raise RuntimeError("Không có ink_centerline_mm.csv (chạy lại bước dựng nét)")
    tol = float(cfg.get("interp_tol_mm", 0.5))
    want = str(cfg.get("interp_method", "AUTO")).upper()
    methods = METHODS if (want == "AUTO" or cfg.get("export_all_interp", True)) else (want,)
    results = [interpolate_letter(strokes, m, tol_mm=tol) for m in methods]
    ranked = rank_methods(results)
    chosen = ranked[0] if want == "AUTO" else next(r for r in results if r["method"] == want)
    return dict(strokes=strokes, results={r["method"]: r for r in results}, ranking=[r["method"] for r in ranked],
                chosen=chosen["method"], tol_mm=tol)


def letter_path_paper(D: Dict[str, Any], cfg: Dict[str, Any], curves: Optional[Dict[str, Any]] = None,
                      method: Optional[str] = None) -> Dict[str, Any]:
    """Letter centre-line from the ink, pen vertical, strokes in writing order, one interpolation method."""
    curves = curves or letter_curves(D, cfg)
    method = method or curves["chosen"]
    res = curves["results"][method]
    strokes = curves["strokes"]
    press_med = np.nanmedian([float(r["bristle_compression_mm"]) for r in D["pen"]
                              if r.get("contact") == "True" and r.get("bristle_compression_mm") not in ("", None)] or [5.0])
    allw = np.concatenate([v["w"] for v in strokes.values()]) if strokes else np.zeros(0)
    allw = allw[np.isfinite(allw)]
    w_med = float(np.median(allw)) if len(allw) else 10.0

    def order_key(sid):
        v = strokes[sid].get("first_touch_s", math.nan)
        return (strokes[sid].get("pen_down_span", 0) or 10 ** 6, v if math.isfinite(v) else math.inf)

    order = sorted((sid for sid in res["strokes"] if "curve" in res["strokes"][sid]), key=order_key)
    lift = -float(cfg["lift_mm"])
    join = float(cfg.get("join_mm", 4.0))

    def press_pts(sid):
        st = res["strokes"][sid]
        w = np.where(np.isfinite(st["width"]), st["width"], w_med)
        z = np.clip(press_med * w / w_med, 0.5, float(cfg["max_press_mm"]))
        return np.c_[st["curve"], z]

    PTS = {sid: press_pts(sid) for sid in order}
    walker = _InkWalker(PTS, junction_mm=float(cfg.get("junction_mm", 6.0)))
    # Pen lifts come from the VIDEO: pieces written in the same pen-down span are joined on the paper (along the
    # ink already written, as the brush did); a lift is made only between pen-down spans (real lifts) or when no
    # ink connects two pieces of one span (short hop, recorded).
    chains: List[List[np.ndarray]] = []
    chain_span: List[int] = []
    hops = 0
    for sid in order:
        pts = PTS[sid]
        span = strokes[sid].get("pen_down_span", 0)
        if chains and strokes[sid].get("dir_source") == "INK_REVEAL_TIME":
            # no brush evidence for this piece's direction: continue from where the brush is
            end = chains[-1][-1][-1, :2]
            if np.linalg.norm(pts[-1, :2] - end) < np.linalg.norm(pts[0, :2] - end):
                pts = pts[::-1]
        if chains and chain_span[-1] == span:
            end = chains[-1][-1][-1]
            if np.linalg.norm(pts[0, :2] - end[:2]) <= join:
                chains[-1].append(pts)
                continue
            path = walker.walk(end[:2], pts[0, :2])
            if path is not None:
                chains[-1].append(path)
                chains[-1].append(pts)
                continue
            if _segment_on_ink(D.get("ink_mask"), end[:2], pts[0, :2]):
                # pen down in the video and the move runs inside the ink blob (skeleton gap in a thick stroke)
                chains[-1].append(pts)
                continue
            hops += 1
        chains.append([pts])
        chain_span.append(span)
    P: List[np.ndarray] = []
    step = float(cfg.get("travel_step_mm", 5.0))
    for ch in chains:
        pts = np.vstack(ch)
        a = np.array([pts[0, 0], pts[0, 1], lift])
        if P:
            # pen-up travel at lift height, sampled every travel_step_mm: one long row would let v2_1's IK
            # pick a far branch (a 'jump') for a move that is only a translation
            b = P[-1]
            n = int(np.linalg.norm(a - b) // step)
            P += [b + (a - b) * k / (n + 1) for k in range(1, n + 1)]
        P.append(a)
        P += list(pts)
        P.append(np.array([pts[-1, 0], pts[-1, 1], lift]))
    P = np.array(P)
    seg = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    t = seg / 30.0  # nominal 30 mm/s (the Realtime window sets the real duration)
    A = np.tile(np.array([0.0, 0.0, 1.0]), (len(P), 1))  # vertical pen: paper +z = into the table
    spans_video = D.get("_spans") or []
    return dict(t=t, P=P, A=A, press_clamped_frames=0, spans=len(chains),
                pen_downs_video=len(spans_video), pen_downs_robot=len(chains), hops_without_ink=hops,
                stroke_spans=[dict(span=sp["span"], t0_s=round(sp["t0"], 3), t1_s=round(sp["t1"], 3),
                                   pieces=[int(k) for k in order if strokes[k].get("pen_down_span") == sp["span"]])
                              for sp in spans_video],
                source=f"INK_CENTERLINE_{method}_WIDTH_TO_PRESS_MODEL", interp_method=method,
                interp_check=dict(passes=res["passes"], max_dev_mm=res["max_dev_mm"], max_miss_mm=res["max_miss_mm"],
                                  tol_mm=curves["tol_mm"]),
                press_median_mm=float(press_med), width_median_mm=w_med)


# ------------------------------------------------------------------ export
def to_robot_rows(tr: Dict[str, Any], cfg: Dict[str, Any], center_xy: np.ndarray,
                  frame: str = "paper") -> Tuple[np.ndarray, Dict[str, Any]]:
    R, t = paper_to_robot(cfg, center_xy, frame)
    P_use = np.asarray(tr["P"], float).copy()
    A_use = np.asarray(tr["A"], float)
    # V29 V6 (R5): per-point brush/ferrule press limit accounting for actual tilt angle
    tilts_pt = np.degrees(np.arccos(np.clip(A_use[:, 2], -1.0, 1.0)))
    hair = cfg.get("brush_hair_length_mm")
    clear = cfg.get("ferrule_clearance_mm")
    press_cap = effective_max_press(cfg)
    if hair is not None and clear is not None and float(hair) > 0:
        geo_cap_arr = np.maximum(0.0, float(hair) * np.cos(np.radians(tilts_pt)) - float(clear))
        per_pt_cap = np.minimum(press_cap, geo_cap_arr)
    else:
        per_pt_cap = np.full(len(P_use), press_cap, dtype=float)
    capped_mask = P_use[:, 2] > per_pt_cap
    press_capped = int(capped_mask.sum())
    if press_capped:
        # Keep the ink contact point on paper fixed while clamping bristle press depth along the pen axis
        hit_xy = P_use[capped_mask, :2] - A_use[capped_mask, :2] * (
            P_use[capped_mask, 2] / np.maximum(A_use[capped_mask, 2], 0.2)
        )[:, None]
        P_use[capped_mask, 2] = per_pt_cap[capped_mask]
        P_use[capped_mask, :2] = hit_xy + A_use[capped_mask, :2] * (
            per_pt_cap[capped_mask] / np.maximum(A_use[capped_mask, 2], 0.2)
        )[:, None]
    Pr = P_use @ R.T + t
    # V29 V5 (R4): apply 3-point calibrated paper plane z(x, y) correction across entire trajectory
    Pr[:, 2] += paper_plane_dz(Pr[:, 0], Pr[:, 1], cfg)
    z_off = effective_z_offset_mm(cfg)
    Pr[:, 2] += z_off                                   # user Z adjustment + dry_run (+30 mm when dry_run=True)
    Ar = A_use @ R.T
    rpy = np.array([R_to_rpy(tool_R_for_axis(a)) for a in Ar])
    rpy = np.degrees(np.unwrap(np.radians(rpy), axis=0))
    tt = tr["t"] - tr["t"][0]
    keep = [0]
    for i in range(1, len(Pr)):
        if np.linalg.norm(Pr[i] - Pr[keep[-1]]) >= float(cfg["min_step_mm"]) and tt[i] > tt[keep[-1]]:
            keep.append(i)
    if keep[-1] != len(Pr) - 1 and np.linalg.norm(Pr[-1] - Pr[keep[-1]]) >= 1e-6 and tt[-1] > tt[keep[-1]]:
        keep.append(len(Pr) - 1)
    k = np.array(keep)
    data = np.c_[Pr[k], rpy[k], tt[k]]
    tilt = np.degrees(np.arccos(np.clip(-Ar[k, 2], -1, 1)))
    info = dict(rows=int(len(k)), dropped_near_duplicates=int(len(Pr) - len(k)),
                path_length_mm=round(float(np.sum(np.linalg.norm(np.diff(data[:, :3], axis=0), axis=1))), 2),
                duration_s=round(float(data[-1, 6]), 3), tilt_from_vertical_deg_max=round(float(tilt.max()), 2),
                z_robot_mm_min=round(float(data[:, 2].min()), 3), z_robot_mm_max=round(float(data[:, 2].max()), 3),
                z_press_cap_mm=press_cap, press_capped_rows=press_capped,
                dry_run=bool(cfg.get("dry_run", False)), effective_z_offset_mm=z_off,
                T_robot_paper=dict(R=R.round(9).tolist(), t_mm=t.round(6).tolist()))
    return data, info


def check_ik_with_v21(data: np.ndarray, v21_dir: Path) -> Dict[str, Any]:
    """Run v2_1's own IK (read-only import, no bytecode written into E:\\datn)."""
    ho_tro = Path(v21_dir) / "ho_tro"
    if not (ho_tro / "dh_nghich.py").is_file():
        return dict(status="SKIPPED_V21_NOT_FOUND", v21_dir=str(v21_dir))
    old = sys.dont_write_bytecode
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(ho_tro))
    try:
        for m in ("dh_nghich", "thong_so_robot"):
            sys.modules.pop(m, None)
        import dh_nghich as nghich  # type: ignore
        import thong_so_robot as ts  # type: ignore
        q0 = np.radians([float(s) for s in nghich.Q0_MAC_DINH.split(",")])
        Rs = nghich.rpy_sang_R_nhieu(np.radians(data[:, 3:6])).tolist()
        Q, loi, nhay = nghich.ik_lien_tuc(Rs, data[:, :3].tolist(), q0)
        qdeg = np.degrees(Q)
        res = dict(status="IK_OK" if not loi and not nhay else ("IK_FAILED" if loi else "IK_BRANCH_JUMP"),
                   failed_points=[dict(row=int(k) + 2, reason=str(r)) for k, r in loi[:20]], failed_count=len(loi),
                   branch_jumps=[dict(row=int(k) + 2, joint=int(j) + 1) for k, j, *_ in nhay[:20]], jump_count=len(nhay),
                   dh=dict(a_mm=list(ts.A_MM), d_mm=list(ts.D_MM), alpha_deg=list(ts.ALPHA_DO)),
                   v21_dir=str(v21_dir))
        if not loi:
            res["q_range_deg"] = [[round(float(qdeg[:, j].min()), 2), round(float(qdeg[:, j].max()), 2)] for j in range(6)]
            res["q_limits_deg"] = [[float(a), float(b)] for a, b in zip(ts.Q_MIN_DO, ts.Q_MAX_DO)]
        return res
    except Exception as e:
        return dict(status="CHECK_ERROR", error=f"{type(e).__name__}: {e}")
    finally:
        sys.path.remove(str(ho_tro))
        for m in ("dh_nghich", "thong_so_robot"):
            sys.modules.pop(m, None)
        sys.dont_write_bytecode = old


def write_v21_excel(
    path: Path,
    data: np.ndarray,
    notes: Optional[List[str]] = None,
    feasibility_rows: Optional[List[List[Any]]] = None,
) -> Path:
    """Sheet 1 (the active sheet v2_1 reads): the rows.  Optional sheet 2 'HUONG_DAN' and sheet 3 'KHA_THI'
    (v2_1 only reads the active sheet, so extra sheets never become trajectory points)."""
    from openpyxl import Workbook

    wb = Workbook()
    ws = wb.active
    ws.title = "chuoi_quy_dao"
    ws.append(HEADER)
    for row in data.tolist():
        ws.append([float(v) for v in row])
    for c in "ABCDEFG":
        ws.column_dimensions[c].width = 13
    if notes:
        wn = wb.create_sheet("HUONG_DAN")
        for line in notes:
            wn.append([line])
        wn.column_dimensions["A"].width = 120
    if feasibility_rows:
        wk = wb.create_sheet("KHA_THI")
        for r_ in feasibility_rows:
            wk.append(list(r_))
        wk.column_dimensions["A"].width = 38
        wk.column_dimensions["B"].width = 48
        wk.column_dimensions["C"].width = 30
        wk.column_dimensions["D"].width = 48
    wb.active = 0
    wb.save(path)
    return path


def letter_body_box(D: Dict[str, Any]) -> Dict[str, Any]:
    """Body of the letter on its paper: the ink of the pen-down stroke with the most ink (diacritics such as the
    hat of Â/Ê/Ô, the horn of Ơ/Ư, the dot of i are separate strokes and are left out). Also the whole-ink box."""
    S = _ink_strokes(D)
    if not S:
        raise RuntimeError("Không có vết mực")
    per: Dict[int, float] = {}
    for v in S.values():
        L = float(np.sum(np.linalg.norm(np.diff(v["xy"], axis=0), axis=1)))
        per[v.get("pen_down_span", 0)] = per.get(v.get("pen_down_span", 0), 0.0) + L
    main = max(per, key=per.get)
    body = np.vstack([v["xy"] for v in S.values() if v.get("pen_down_span", 0) == main])
    allp = np.vstack([v["xy"] for v in S.values()])
    return dict(body_lo=body.min(axis=0), body_hi=body.max(axis=0), all_lo=allp.min(axis=0), all_hi=allp.max(axis=0),
                main_span=main)


def scale_trajectory(tr: Dict[str, Any], center_xy: np.ndarray, s: float, scale_z: bool, cfg: Dict[str, Any]) -> Dict[str, Any]:
    """Scale a paper-frame trajectory about center_xy: x, y by s; the pressing depth (paper z > 0) by s too when
    scale_z (a smaller letter needs a thinner stroke = lighter press), clamped to [min_press_mm, max_press_mm];
    pen-up heights are kept (the lift must stay safe)."""
    P = tr["P"].copy()
    A = tr.get("A")
    # scale the point where the pen AXIS meets the paper (the ink point), then put the tip back along the axis:
    # a tilted pen keeps pivoting about the ink and keeps approaching along its own axis
    k = (P[:, 2] / np.maximum(A[:, 2], 0.2))[:, None] if A is not None else np.zeros((len(P), 1))
    hit = P[:, :2] - (A[:, :2] * k if A is not None else 0.0)
    hit = (hit - np.asarray(center_xy)[:2]) * s + np.asarray(center_xy)[:2]
    press_scale = max(float(cfg.get("press_scale", 1.0)), 0.0)
    down = P[:, 2] > 0
    if scale_z:
        # the STROKE WIDTH scales with the letter; the press that gives the scaled width comes from the
        # calibrated press <-> width model, then multiplied by user press_scale, then capped at z_press_cap_mm (8 mm) AFTER scaling!
        from .expressive_path import press_from_width, width_from_press
        z_scaled = press_from_width(width_from_press(P[down, 2]) * s) * press_scale
        P[down, 2] = np.clip(z_scaled, float(cfg.get("min_press_mm", 0.5)), effective_max_press(cfg))
    elif abs(press_scale - 1.0) > 1e-9:
        P[down, 2] = np.clip(P[down, 2] * press_scale, float(cfg.get("min_press_mm", 0.5)), effective_max_press(cfg))
    small = small_letter_settings(s, cfg)
    if small["lift_ratio"] < 1.0:
        up = P[:, 2] < 0                      # pen-up heights: lower lift for a small letter (fewer air knots)
        P[up, 2] *= small["lift_ratio"]
    if bool(cfg.get("adaptive_lift", False)) and bool(cfg.get("small_letter_tuning", True)) and s < 1.0:
        down_m = P[:, 2] > 0
        up_m = P[:, 2] < 0
        if down_m.any() and up_m.any():
            p95_z = float(np.percentile(P[down_m, 2], 95))
            lift_min = max(float(cfg.get("adaptive_lift_min_mm", 6.0)), 6.0)
            lift_cap = max(lift_min, float(cfg.get("adaptive_lift_press_factor", 1.5)) * p95_z)
            # Paper frame z < 0 is above paper: trim redundant excess height above lift_cap
            P[up_m, 2] = np.maximum(P[up_m, 2], -lift_cap)
            # V29 R4 safety: ensure every intra-letter pen-up travel apex clears paper by at least lift_min + 0.5 mm
            # (so after d1 resampling clearance remains >= 6.0 mm even on short diacritic hops!)
            target_peak = max(lift_min + 0.5, 7.5)
            i_u, n_u = 0, len(P)
            while i_u < n_u:
                if not up_m[i_u]:
                    i_u += 1
                    continue
                g0 = i_u
                while i_u < n_u and up_m[i_u]:
                    i_u += 1
                g1 = i_u
                if g0 > 0 and g1 < n_u:
                    cur_peak = float(-P[g0:g1, 2].min())
                    if 0.05 < cur_peak < target_peak:
                        P[g0:g1, 2] *= (target_peak / cur_peak)
    if A is not None:
        P[:, :2] = hit + A[:, :2] * (P[:, 2] / np.maximum(A[:, 2], 0.2))[:, None]
    else:
        P[:, :2] = hit
    out = dict(tr, P=P, scale=s, scale_z=bool(scale_z), press_scale=press_scale, small_letter=small)
    if A is not None and bool(cfg.get("stabilize_touchdown_lift_angles", True)):
        out = stabilize_touchdown_lift_angles(out, cfg)
    lock_true = bool(cfg.get("lock_true_video_angle", True))
    if not lock_true:
        vert_bias = float(cfg.get("small_tilt_vertical_bias", 0.0)) if bool(cfg.get("small_letter_tuning", True)) else 0.0
        if A is not None and (small.get("tilt_keep", 1.0) < 1.0 or vert_bias > 0.0):
            out = scale_tilt_keep_ink(out, small["tilt_keep"], vertical_bias=vert_bias)
    # V31 Việc 1: arc-length smoothing sigma ONLY when explicitly requested (e.g., minimal anti-plunge sigma),
    # NEVER altering tilt scale k (k is locked to 1.00) and independent of letter size!
    sig_ax = float(cfg.get("small_axis_smooth_mm", 0.0)) if lock_true else float(small.get("axis_sigma_mm", 0.0))
    if A is not None and sig_ax > 0.0:
        out = smooth_axis_keep_ink(out, sig_ax)
    return out


def stabilize_touchdown_lift_angles(tr: Dict[str, Any], cfg: Dict[str, Any]) -> Dict[str, Any]:
    """V31 Directive 2a: move wrist rotation at stroke touchdown and lift-off INTO the air approach/lift.
    - At touchdown of each pen-down run: pen axis = stable median axis over the initial [w_lo, w_hi] mm
      (default 1.5–3.0 mm) of the stroke; wrist finishes rotating in air BEFORE touching paper, then blends
      smoothly into the video's true axis over [w_lo, w_hi] mm while keeping the ink contact point 100% fixed!
    - At lift-off of each pen-down run: hold stable median axis over the final [w_lo, w_hi] mm right up to
      paper exit, and perform post-stroke rotation in the air bridge AFTER lifting off paper!
    - Every air bridge is re-SLERPed uniformly along 3D arc length so air rotation stays smooth."""
    P = np.asarray(tr["P"], float).copy()
    A = np.asarray(tr["A"], float).copy()
    if len(P) < 4 or A.shape != P.shape:
        return tr
    A = A / np.maximum(np.linalg.norm(A, axis=1, keepdims=True), 1e-12)
    win = cfg.get("touchdown_stable_window_mm", [1.5, 3.0])
    w_lo = float(win[0]) if isinstance(win, (list, tuple)) and len(win) >= 2 else 1.5
    w_hi = float(win[1]) if isinstance(win, (list, tuple)) and len(win) >= 2 else 3.0
    on = P[:, 2] > 0.01
    if not on.any():
        return tr

    # Preserve exact ink contact point on paper throughout any axis update
    k_hit = (P[:, 2] / np.maximum(A[:, 2], 0.2))[:, None]
    hit = P[:, :2] - A[:, :2] * k_hit
    A_new = A.copy()
    adj_mask = np.zeros(len(P), dtype=bool)
    n = len(P)
    i = 0
    runs: List[Tuple[int, int]] = []
    while i < n:
        if not on[i]:
            i += 1
            continue
        s0 = i
        while i < n and on[i]:
            i += 1
        e0 = i - 1
        runs.append((s0, e0))
        if e0 - s0 < 4:
            continue
        # Cumulative 2D ink-hit arc length along the stroke run
        dh = np.linalg.norm(np.diff(hit[s0:e0 + 1], axis=0), axis=1)
        s_run = np.r_[0.0, np.cumsum(dh)]
        L_run = float(s_run[-1])
        if L_run < 1.0:
            continue
        lo_eff = min(w_lo, 0.25 * L_run)
        hi_eff = min(w_hi, 0.45 * L_run)
        if hi_eff <= lo_eff + 1e-6:
            hi_eff = min(L_run, lo_eff + 0.5)

        # Touchdown stable axis = unit-normalized median of A in [lo_eff, hi_eff] mm (or [2.5, 4.5] if still rotating > 5 deg)
        m_st = (s_run >= lo_eff) & (s_run <= hi_eff)
        if not m_st.any():
            m_st = s_run <= hi_eff
        a_st_win = A[s0:e0 + 1][m_st]
        # If the initial [1.5, 3.0] window is still mid-pivot (> 5 deg internal swing), look just past it [2.5, 4.5] mm
        if len(a_st_win) >= 2 and L_run >= 5.0:
            sw = math.degrees(math.acos(float(np.clip(np.dot(a_st_win[0], a_st_win[-1]), -1.0, 1.0))))
            if sw > 5.0:
                hi_eff = min(max(w_hi + 1.5, 4.5), 0.45 * L_run)
                lo_eff = min(max(w_lo + 0.5, 2.0), 0.30 * L_run)
                m_st2 = (s_run >= lo_eff) & (s_run <= hi_eff)
                if m_st2.any():
                    a_st_win = A[s0:e0 + 1][m_st2]
        a_st = np.median(a_st_win, axis=0)
        a_st = a_st / max(float(np.linalg.norm(a_st)), 1e-12)
        ang_st0 = math.degrees(math.acos(float(np.clip(np.dot(A[s0], a_st), -1.0, 1.0))))
        if ang_st0 >= 0.5:
            # Build candidate touchdown blend and accept ONLY if it strictly reduces (never steepens!) angular rate
            cand_A = A_new[s0:e0 + 1].copy()
            cand_m = np.zeros(e0 - s0 + 1, dtype=bool)
            for loc_k in range(e0 - s0 + 1):
                sk = float(s_run[loc_k])
                if sk <= lo_eff:
                    cand_A[loc_k] = a_st
                    cand_m[loc_k] = True
                elif sk < hi_eff:
                    u = (sk - lo_eff) / max(hi_eff - lo_eff, 1e-6)
                    u_sm = u * u * (3.0 - 2.0 * u)
                    cand_A[loc_k] = _slerp_unit(a_st, A[s0 + loc_k], u_sm)
                    cand_m[loc_k] = True
                else:
                    break
            k_chk = int(np.searchsorted(s_run, min(L_run, hi_eff + 2.0), side="right"))
            if k_chk >= 2:
                ds_c = np.maximum(dh[:k_chk - 1], 0.15)
                orig_r = np.degrees(np.arccos(np.clip(np.sum(A[s0:s0 + k_chk - 1] * A[s0 + 1:s0 + k_chk], axis=1), -1.0, 1.0))) / ds_c
                new_r = np.degrees(np.arccos(np.clip(np.sum(cand_A[:k_chk - 1] * cand_A[1:k_chk], axis=1), -1.0, 1.0))) / ds_c
                if float(new_r.max()) <= float(orig_r.max()) + 0.25:
                    A_new[s0:e0 + 1] = cand_A
                    adj_mask[s0:e0 + 1] |= cand_m

        # Lift-off stable axis = unit-normalized median of A in last [lo_eff, hi_eff] mm
        lo_e = min(w_lo, 0.25 * L_run)
        hi_e = min(w_hi, 0.45 * L_run)
        if hi_e <= lo_e + 1e-6:
            hi_e = min(L_run, lo_e + 0.5)
        s_rev = L_run - s_run
        m_en = (s_rev >= lo_e) & (s_rev <= hi_e)
        if not m_en.any():
            m_en = s_rev <= hi_e
        a_en = np.median(A_new[s0:e0 + 1][m_en], axis=0)
        a_en = a_en / max(float(np.linalg.norm(a_en)), 1e-12)
        ang_en0 = math.degrees(math.acos(float(np.clip(np.dot(A_new[e0], a_en), -1.0, 1.0))))
        if ang_en0 >= 0.5:
            cand_A = A_new[s0:e0 + 1].copy()
            cand_m = np.zeros(e0 - s0 + 1, dtype=bool)
            for loc_k in range(e0 - s0, -1, -1):
                rk = float(s_rev[loc_k])
                if rk <= lo_e:
                    cand_A[loc_k] = a_en
                    cand_m[loc_k] = True
                elif rk < hi_e:
                    u = (rk - lo_e) / max(hi_e - lo_e, 1e-6)
                    u_sm = u * u * (3.0 - 2.0 * u)
                    cand_A[loc_k] = _slerp_unit(a_en, A_new[s0 + loc_k], u_sm)
                    cand_m[loc_k] = True
                else:
                    break
            k_start = max(0, int(np.searchsorted(s_run, max(0.0, L_run - hi_e - 2.0), side="left")))
            if (e0 - s0) - k_start >= 1:
                ds_c = np.maximum(dh[k_start:], 0.15)
                orig_r = np.degrees(np.arccos(np.clip(np.sum(A_new[s0 + k_start:e0] * A_new[s0 + k_start + 1:e0 + 1], axis=1), -1.0, 1.0))) / ds_c
                new_r = np.degrees(np.arccos(np.clip(np.sum(cand_A[k_start:-1] * cand_A[k_start + 1:], axis=1), -1.0, 1.0))) / ds_c
                if float(new_r.max()) <= float(orig_r.max()) + 0.25:
                    A_new[s0:e0 + 1] = cand_A
                    adj_mask[s0:e0 + 1] |= cand_m

    # Update on-paper tip XY so ink contact point `hit` stays 100.000% fixed!
    P[on, :2] = hit[on] + A_new[on, :2] * (P[on, 2] / np.maximum(A_new[on, 2], 0.2))[:, None]

    # Propagate stabilized touchdown/lift axes into air approach, intra-letter air bridges, and final lift!
    if runs:
        first_s0 = runs[0][0]
        if first_s0 > 0:
            A_new[:first_s0] = A_new[first_s0]
            # Keep initial vertical approach aligned along A_new[first_s0]
            P[:first_s0, :2] = hit[first_s0] + A_new[first_s0, :2] * (P[:first_s0, 2] / max(float(A_new[first_s0, 2]), 0.2))[:, None]
        last_e0 = runs[-1][1]
        if last_e0 < n - 1:
            A_new[last_e0 + 1:] = A_new[last_e0]
            P[last_e0 + 1:, :2] = hit[last_e0] + A_new[last_e0, :2] * (P[last_e0 + 1:, 2] / max(float(A_new[last_e0, 2]), 0.2))[:, None]
        # Uniform 3D arc-length SLERP across every intra-letter air bridge between consecutive runs
        for (s_prev, e_prev), (s_nxt, e_nxt) in zip(runs[:-1], runs[1:]):
            if s_nxt > e_prev + 1:
                pts_g = P[e_prev:s_nxt + 1]
                ds_g = np.linalg.norm(np.diff(pts_g, axis=0), axis=1)
                sc_g = np.r_[0.0, np.cumsum(ds_g)]
                L_g = max(float(sc_g[-1]), 1e-9)
                a0_g, a1_g = A_new[e_prev], A_new[s_nxt]
                for g_k in range(e_prev + 1, s_nxt):
                    frac = float(sc_g[g_k - e_prev] / L_g)
                    A_new[g_k] = _slerp_unit(a0_g, a1_g, frac)

    return dict(tr, P=P, A=A_new, touchdown_lift_adjusted_mask=adj_mask)


def scale_tilt_keep_ink(tr: Dict[str, Any], keep: float, vertical_bias: float = 0.0) -> Dict[str, Any]:
    """Pull every pen axis toward the letter's mean on-paper axis (keep = 1: unchanged, 0: constant axis),
    optionally blending the static mean axis toward vertical [0, 0, 1] by `vertical_bias` (V29 R1: cuts J3
    Jacobian and widens q5 margin); on-paper samples keep their exact ink hit point & press depth."""
    P = np.asarray(tr["P"], float)
    A = np.asarray(tr["A"], float)
    on = P[:, 2] > 0
    if not on.any():
        return tr
    m = A[on].mean(axis=0)
    m = m / max(float(np.linalg.norm(m)), 1e-9)
    vb = float(np.clip(vertical_bias, 0.0, 1.0))
    if vb > 0.0:
        m_target = (1.0 - vb) * m + vb * np.array([0.0, 0.0, 1.0])
        m_target = m_target / max(float(np.linalg.norm(m_target)), 1e-9)
    else:
        m_target = m
    An = m_target + (A - m) * float(keep)
    An = An / np.maximum(np.linalg.norm(An, axis=1, keepdims=True), 1e-9)
    k = (P[:, 2] / np.maximum(A[:, 2], 0.2))[:, None]
    hit = P[:, :2] - A[:, :2] * k
    P2 = P.copy()
    P2[on, :2] = hit[on] + An[on, :2] * (P[on, 2] / np.maximum(An[on, 2], 0.2))[:, None]
    return dict(tr, P=P2, A=An)


def effective_d1_step(body_height_mm: float, cfg: Dict[str, Any]) -> float:
    """d1 spacing for v2_1.  2 mm knots cut the corners of a small letter (40 mm: C ink IoU 0.886 with 2 mm
    knots, 0.922 with 1 mm = the Excel path itself); so letters with a body height <= small_letter_mm get
    small_d1_step_mm (default 1 mm).  The value MUST be typed in v2_1 'Khoảng cách hai điểm d1'."""
    base = float(cfg.get("d1_step_mm", 3.0))
    if bool(cfg.get("d1_step_auto", False)) and 0 < body_height_mm <= float(cfg.get("small_letter_mm", 60.0)):
        return min(base, float(cfg.get("small_d1_step_mm", 1.0)))
    return base


def small_letter_settings(s: float, cfg: Dict[str, Any]) -> Dict[str, Any]:
    """V31 Việc 1: when lock_true_video_angle is True (default), tilt_keep is ALWAYS locked to 1.0 (angle never
    changes with letter size); only pen-up lift_ratio adapts with size. Arc-length sigma comes solely from
    explicit small_axis_smooth_mm (0.0 by default)."""
    lock_true = bool(cfg.get("lock_true_video_angle", True))
    lim = float(cfg.get("small_letter_scale", 0.8))
    if s >= lim or not bool(cfg.get("small_letter_tuning", True)):
        return dict(active=False, lift_ratio=1.0, axis_sigma_mm=float(cfg.get("small_axis_smooth_mm", 0.0)) if lock_true else 0.0, tilt_keep=1.0)
    lift = float(cfg["lift_mm"])
    lift_new = min(lift, max(float(cfg.get("small_lift_min_mm", 10.0)), lift * s))
    if lock_true:
        return dict(active=True, lift_ratio=lift_new / max(lift, 1e-6), lift_mm=round(lift_new, 2),
                    axis_sigma_mm=float(cfg.get("small_axis_smooth_mm", 0.0)),
                    tilt_keep=1.0)
    med_s = float(cfg.get("medium_letter_scale", 0.35))
    tk = float(cfg.get("medium_tilt_keep", 1.0)) if s >= med_s else float(cfg.get("small_tilt_keep", 1.0))
    return dict(active=True, lift_ratio=lift_new / max(lift, 1e-6), lift_mm=round(lift_new, 2),
                axis_sigma_mm=float(cfg.get("small_axis_smooth_mm", 0.0)),
                tilt_keep=tk)


def smooth_axis_keep_ink(tr: Dict[str, Any], sigma_mm: float) -> Dict[str, Any]:
    """Gaussian-smooth the pen axis along the 3D tip path (sigma in mm of the final path); on-paper samples keep
    their ink point (the tip is moved along the new axis), pen-up samples keep their tip."""
    from .expressive_path import _gauss_along
    P = np.asarray(tr["P"], float)
    A = np.asarray(tr["A"], float)
    if len(P) < 3 or sigma_mm <= 0:
        return tr
    s_arc = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    An = _gauss_along(s_arc, A, sigma_mm)
    An = An / np.maximum(np.linalg.norm(An, axis=1, keepdims=True), 1e-9)
    on = P[:, 2] > 0
    k = (P[:, 2] / np.maximum(A[:, 2], 0.2))[:, None]
    hit = P[:, :2] - A[:, :2] * k
    P2 = P.copy()
    P2[on, :2] = hit[on] + An[on, :2] * (P[on, 2] / np.maximum(An[on, 2], 0.2))[:, None]
    return dict(tr, P=P2, A=An)


def render_direction_check(rd: Path, tr: Dict[str, Any], cfg: Dict[str, Any], out_png: Path, ppm: float = 4.0) -> Optional[Path]:
    """Picture to check the letter path: the finished sheet (top-down) turned to READING orientation, with the
    robot letter path drawn on it - colour = writing order (blue -> red), arrows = direction, numbers = pen-down
    order. Right of it the same path as the robot sees it from its base (reading direction = robot -y)."""
    import cv2
    img_p = rd / "stroke_reconstruction" / "sheet_final_topdown_4px_per_mm.png"
    sheet = cv2.imdecode(np.fromfile(str(img_p), np.uint8), cv2.IMREAD_GRAYSCALE) if img_p.is_file() else None
    W, H = 210.0, 297.0
    a = float(cfg.get("paper_to_reading_deg", 180.0)) % 360
    Rr = paper_to_reading(cfg)
    # reading frame of the sheet: rotate about the sheet centre
    c = np.array([W / 2, H / 2, 0.0])
    P = (tr["P"] - c) @ Rr.T + c
    if sheet is None:
        sheet = np.full((int(H * ppm), int(W * ppm)), 235, np.uint8)
    k = int(round(a / 90.0)) % 4
    sheet = np.rot90(sheet, -k).copy() if k else sheet          # image y is down: +angle = clockwise in the picture
    if k % 2:
        P = (tr["P"] - c) @ Rr.T + np.array([H / 2, W / 2, 0.0])
    img = cv2.cvtColor(sheet, cv2.COLOR_GRAY2BGR)
    img = (0.55 * img + 0.45 * 255).astype(np.uint8)
    uv = np.round(P[:, :2] * ppm).astype(int)
    on = P[:, 2] >= -0.5                      # paper z: + into the table = brush pressed
    n = len(P)
    cm = cv2.applyColorMap(np.linspace(0, 255, n).astype(np.uint8).reshape(-1, 1), cv2.COLORMAP_JET).reshape(-1, 3)
    no = 0
    for i in range(1, n):
        if on[i] and on[i - 1]:
            cv2.line(img, tuple(uv[i - 1]), tuple(uv[i]), tuple(int(x) for x in cm[i]), 3, cv2.LINE_AA)
            if i % 40 == 0:
                d = uv[i] - uv[i - 1]
                L = float(np.hypot(*d))
                if L > 0:
                    cv2.arrowedLine(img, tuple(uv[i - 1]), tuple((uv[i - 1] + 16 * d / L).astype(int)), (0, 0, 0), 2, tipLength=0.6)
        if on[i] and not on[i - 1]:
            no += 1
            cv2.circle(img, tuple(uv[i]), 7, (0, 0, 0), -1)
            cv2.putText(img, str(no), tuple(uv[i] + np.array([9, -6])), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 2)
    cv2.putText(img, "Chieu doc chu (nguoi viet) + duong robot: xanh->do = thu tu, so = lan dat but", (10, 26),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (40, 40, 40), 1)
    if "pen_downs_video" in tr:
        nv = sum(1 for sp in tr.get("stroke_spans", []) if sp.get("pieces"))
        cv2.putText(img, f"Net (dat but) theo video: {nv}   robot: {tr['pen_downs_robot']}", (10, 52),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 160) if nv != tr["pen_downs_robot"] else (0, 110, 0), 2)
    ok, buf = cv2.imencode(".png", img)
    out_png = Path(out_png)
    buf.tofile(str(out_png))
    return out_png


def export_for_chay_quy_dao(run_dir: Path | str, modes: Sequence[str] = ("EXPRESSIVE",),
                            config: Optional[Dict[str, Any]] = None, check_ik: bool = True) -> Dict[str, Any]:
    rd = Path(run_dir).resolve()
    cfg = dict(DEFAULTS)
    cfg.update(config or {})
    D = _load_run(rd)
    out = rd / "robot_chay_quy_dao"
    out.mkdir(parents=True, exist_ok=True)
    # one placement for both modes: centre of the letter path bbox on the paper
    lp = np.array([[float(r["x_paper_mm"]), float(r["y_paper_mm"])] for r in D["ink"] if r.get("x_paper_mm") not in ("", None)]) if D.get("ink") else None
    if (lp is None or not len(lp)) and D["letter"]:
        lp = np.array([[float(r["x_paper_mm"]), float(r["y_paper_mm"])] for r in D["letter"]])
    if lp is None or not len(lp):
        lp = np.array([[float(r["axis_x_paper_mm"]), float(r["axis_y_paper_mm"])] for r in D["pen"] if r.get("axis_x_paper_mm")])
    center = (lp.min(0) + lp.max(0)) / 2.0
    report: Dict[str, Any] = dict(label="ROBOT_D1_FOR_V2_1_CHAY_QUY_DAO_CHINH_XAC", run_dir=str(rd), ink_source=D["ink_source"],
                                  placement_status=cfg.get("placement_status", "PLACEMENT_SPECIFIED_BY_USER_NOT_MEASURED"), config=cfg,
                                  letter_center_paper_mm=center.round(3).tolist(), files={},
                                  how_to_run=["Mở ROBOT_V2_2\\MO_ROBOT_V2_2.cmd -> Realtime.",
                                              "Nhập quỹ đạo từ Excel -> chọn file chay_quy_dao_robot.xlsx.",
                                              f"Đặt Khoảng cách d1 = {cfg.get('d1_step_mm', 2.0):g} mm trong v2_1; xem d1_curve để kiểm tra sai lệch nội suy.",
                                              "Đặt thời gian d1 (s) theo duration_s trong báo cáo (hoặc lâu hơn) -> Bắt đầu d -> d1 -> d2."])
    curves = None

    target_h = float(cfg.get("letter_height_mm", 0.0) or 0.0)
    s_letter = 1.0
    if target_h > 0:
        bb = letter_body_box(D)
        s_letter = target_h / max(float(bb["body_hi"][1] - bb["body_lo"][1]), 1e-6)
        cfg = dict(cfg, d1_step_mm=effective_d1_step(target_h, cfg))
        report["letter_scale"] = dict(target_body_height_mm=target_h, scale=round(s_letter, 4),
                                      scale_z=bool(cfg.get("scale_z", True)),
                                      written_body_height_mm=round(float(bb["body_hi"][1] - bb["body_lo"][1]), 2))

    def finish(tr: Dict[str, Any], name: str, folder: Path) -> Dict[str, Any]:
        if s_letter != 1.0:
            from .expressive_path import retime_scaled
            t_new = retime_scaled(tr["t"], tr["P"], s_letter)
            tr = scale_trajectory(tr, center, s_letter, bool(cfg.get("scale_z", True)), cfg)
            tr = dict(tr, t=t_new)
        data, info = to_robot_rows(tr, cfg, center)
        v21_ready_rows = v41_ready_rows  # default false delegates to the unchanged planner
        dense = data                  # tool curve; the Excel gets the d1 knots taken on it (v2_1 gets the same)
        data, info["d1_knots"], info["timer4_v2_1"] = v21_ready_rows(data, cfg)
        ext_up = float((info.get("d1_knots") or {}).get("tail_extension_up_mm") or 0.0)
        if ext_up > 0.0 and len(dense) >= 2:
            end_up = dense[-1].copy()
            end_up[2] += ext_up
            if end_up.shape[0] > 6:
                end_up[6] += ext_up / 20.0
            dense = np.vstack([dense, end_up])
        if bool(cfg.get("workspace_check", True)):
            info["workspace_safety"] = check_workspace_safety(data, cfg, info["T_robot_paper"])
        info["rows"] = int(len(data))
        out_name = dry_run_filename(name, cfg)
        from .feasibility import evaluate_feasibility, feasibility_sheet_rows
        feas_rep = evaluate_feasibility(
            data, cfg, step_mm=float(cfg.get("d1_step_mm", 2.0)),
            realtime_v2_1=(info.get("timer4_v2_1") or {}).get("realtime_v2_1"),
        )
        info["feasibility"] = feas_rep
        write_v21_excel(folder / out_name, data, feasibility_rows=feasibility_sheet_rows(feas_rep))
        actual_curve = None
        if name == ROBOT_FILE:
            try:
                from .d1_preview import preview
                actual_curve, info["d1_curve"] = preview(data, cfg, folder, n_per_knot=20, ref_dense=dense)
                if actual_curve is not None and "xyz" in actual_curve:
                    from .accuracy_audit import evaluate_b1_spline_accuracy
                    b1_single = evaluate_b1_spline_accuracy(
                        data, dense, cfg, step_mm=float(cfg.get("d1_step_mm", 2.0)),
                        n_per_knot=20, T_robot_paper=info["T_robot_paper"],
                        precomputed_curve=actual_curve, sim_curve=actual_curve,
                    )
                    if isinstance(info.get("feasibility"), dict):
                        info["feasibility"]["accuracy_b1"] = b1_single
                        write_v21_excel(folder / out_name, data, feasibility_rows=feasibility_sheet_rows(info["feasibility"], accuracy_b1=b1_single))
                if actual_curve is not None and "xyz" in actual_curve and D.get("ink_mask") is not None:
                    from .expressive_path import simulate_ink, score_ink
                    tf=info["T_robot_paper"]; rr=np.asarray(tf["R"]); tt=np.asarray(tf["t_mm"])
                    pred=dict(P=(actual_curve["xyz"]-tt)@rr, A=actual_curve["axis"]@rr)
                    info["d1_curve"]["ink_scores"] = score_ink(simulate_ink(pred,D["ink_mask"].shape),D["ink_mask"])
            except Exception as exc:
                info["d1_curve"] = dict(status="PREVIEW_ERROR",error=f"{type(exc).__name__}: {exc}",acceptance_status="NOT_ASSESSED")
        if name == ROBOT_FILE:
            try:
                from .nib_view import render_nib
                info["nib"] = render_nib(data, folder / "ngoi_but.png",
                                         paper_z=float(cfg["paper_z_robot_mm"]),
                                         title=rd.parent.parent.name, curve=actual_curve)
                report["nib_image"] = "ngoi_but.png"
            except Exception as exc:
                info["nib"] = f"ERROR {type(exc).__name__}: {exc}"
        info.update(source=tr["source"], spans=tr["spans"], press_clamped_frames=tr["press_clamped_frames"])
        for k in ("pose_spikes_dropped", "interp_method", "interp_check", "pen_downs_video", "pen_downs_robot",
                  "hops_without_ink", "stroke_spans"):
            if k in tr:
                info[k] = tr[k]
        if tr.get("tracking_gaps_bridged"):
            info["tracking_gaps_bridged"] = tr["tracking_gaps_bridged"]
        for k in ("press_median_mm", "width_median_mm"):
            if k in tr:
                info[k] = round(tr[k], 3)
        if check_ik:
            info["ik_check_v2_1"] = check_ik_with_v21(data, Path(cfg["v21_dir"]))
        return info

    sim_tr: Dict[str, Dict[str, Any]] = {}
    for mode in modes:
        if mode == "PEN_MEASURED":
            tr_pm = pen_measured_paper(D, cfg)
            sim_tr["PEN_MEASURED"] = tr_pm
            report["files"]["pen_measured_chay_quy_dao.xlsx"] = finish(tr_pm, "pen_measured_chay_quy_dao.xlsx", out)
            continue
        if mode == "EXPRESSIVE":
            from .path_select import select_expressive_path
            tr_ex, path_sel = select_expressive_path(D, cfg, rd, center)
            sim_tr["EXPRESSIVE"] = tr_ex
            report["path_select"] = path_sel
            info = finish(tr_ex, ROBOT_FILE, out)
            info["expressive"] = {k: v for k, v in tr_ex["expressive"].items() if k != "runs"}
            info["expressive"]["strokes"] = tr_ex["expressive"]["runs"]
            report["files"][ROBOT_FILE] = info
            report["main_file"] = ROBOT_FILE
            try:
                render_direction_check(rd, tr_ex, cfg, out / "kiem_tra_huong_chu.png")
                report["direction_check_png"] = "kiem_tra_huong_chu.png"
            except Exception as exc:
                report["direction_check_png"] = f"ERROR {type(exc).__name__}: {exc}"
            continue
        curves = curves or letter_curves(D, cfg)
        tr_lp = letter_path_paper(D, cfg, curves)
        sim_tr["LETTER_PATH"] = tr_lp
        report["files"]["letter_path_chay_quy_dao.xlsx"] = finish(tr_lp, "letter_path_chay_quy_dao.xlsx", out)
        try:
            render_direction_check(rd, tr_lp, cfg, out / "kiem_tra_huong_chu.png")
            report["direction_check_png"] = "kiem_tra_huong_chu.png"
        except Exception as exc:
            report["direction_check_png"] = f"ERROR {type(exc).__name__}: {exc}"
        if cfg.get("export_all_interp", True):
            sub = out / "noi_suy"
            sub.mkdir(exist_ok=True)
            comp = []
            for m in curves["ranking"]:
                r = curves["results"][m]
                info = finish(letter_path_paper(D, cfg, curves, m), f"letter_path_{m}.xlsx", sub)
                comp.append(dict(rank=len(comp) + 1, method=m, label_vi=r["label_vi"], passes_stroke_path=r["passes"],
                                 max_dev_mm=r["max_dev_mm"], max_miss_mm=r["max_miss_mm"], tol_mm=curves["tol_mm"],
                                 curvature_step_p99=round(r["kappa_jump_p99"], 6), curvature_change_rms=round(r["kappa_jump_rms"], 6), length_mm=r["length_mm"],
                                 rows=info["rows"], ik=(info.get("ik_check_v2_1") or {}).get("status"),
                                 file=f"noi_suy/letter_path_{m}.xlsx", chosen=(m == curves["chosen"])))
            report["interpolation_comparison"] = comp
            with (sub / "so_sanh_noi_suy.csv").open("w", encoding="utf-8-sig", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(comp[0].keys()))
                w.writeheader()
                w.writerows(comp)
    # predicted ink of each robot path (calibrated press -> width model) against the real top-down ink
    if D.get("ink_mask") is not None and sim_tr:
        try:
            from .expressive_path import simulate_ink, score_ink, render_ink_compare, PRESS_WIDTH_MODEL
            sims = {k: simulate_ink(v, D["ink_mask"].shape) for k, v in sim_tr.items()}
            scores = {k: score_ink(v, D["ink_mask"]) for k, v in sims.items()}
            order = [k for k in ("EXPRESSIVE", "LETTER_PATH", "PEN_MEASURED") if k in sims]
            render_ink_compare(D["ink_mask"], {k: sims[k] for k in order}, scores, out / "mo_phong_muc_so_sanh.png",
                               float(cfg.get("paper_to_reading_deg", 180.0)))
            from .expressive_path import render_video_compare
            sheet = None
            sp = rd / "stroke_reconstruction" / "sheet_final_topdown_4px_per_mm.png"
            if sp.is_file():
                import cv2
                sheet = cv2.imdecode(np.fromfile(str(sp), np.uint8), cv2.IMREAD_COLOR)
            k0 = order[0]
            render_video_compare(sheet, D["ink_mask"], sims[k0], scores[k0], out / "so_sanh_video_robot.png",
                                 float(cfg.get("paper_to_reading_deg", 180.0)), title=rd.parent.parent.name,
                                 tr=sim_tr.get("EXPRESSIVE"))
            if "EXPRESSIVE" in sim_tr and "video_samples" in sim_tr["EXPRESSIVE"]:
                from .video_check import compare_with_video, independent_metrics
                from .expressive_path import _InkField
                ink_f = _InkField(D["ink_mask"])
                vc = compare_with_video(sim_tr["EXPRESSIVE"], ink_f)
                vc["pen_downs_video"] = len(D.get("_spans") or [])
                vc["path_order"] = sim_tr["EXPRESSIVE"].get("path_order")
                vc["independent"] = independent_metrics(D, sim_tr["EXPRESSIVE"], cfg, ink=ink_f,
                                                        curves=curves, vc_summary=vc.get("summary"))
                report["video_check"] = vc
            report["ink_simulation"] = dict(scores=scores, image="mo_phong_muc_so_sanh.png",
                                            model_status=PRESS_WIDTH_MODEL["status"],
                                            note="Mực dự đoán = vết lông bút theo mô hình nhấn->độ dày hiệu chuẩn từ 27 video; "
                                                 "EXPRESSIVE dùng chính mô hình này để chọn lực nhấn nên điểm của nó một phần là tự nhất quán.")
            with (out / "so_sanh_mo_phong_muc.csv").open("w", encoding="utf-8-sig", newline="") as f:
                w = csv.writer(f)
                w.writerow(["mode", "iou", "precision", "recall", "width_corr", "width_mae_mm"])
                for k in order:
                    sc = scores[k]
                    w.writerow([k] + [sc.get(c) for c in ("iou", "precision", "recall", "width_corr", "width_mae_mm")])
        except Exception as exc:
            report["ink_simulation"] = f"ERROR {type(exc).__name__}: {exc}"
    (out / "robot_chay_quy_dao_manifest.json").write_text(json.dumps(report, ensure_ascii=False, indent=1, default=float), encoding="utf-8")
    return report


def _v41_export_events(dense, cfg):
    """Reference corner and touchdown/lift indices; no character-specific rules."""
    D = np.asarray(dense, float)
    if len(D) < 3:
        return []
    z = D[:, 2] - paper_plane_z_at(D[:, 0], D[:, 1], cfg) - effective_z_offset_mm(cfg)
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(D[:, :3], axis=0), axis=1))]
    step = max(float(cfg.get("d1_step_mm", 3.0)), 0.5)
    events = {}
    for i in np.flatnonzero((z[:-1] < 0) != (z[1:] < 0)):
        j = int(i if abs(z[i]) <= abs(z[i+1]) else i+1)
        events[j] = dict(index=j, kind="TOUCHDOWN_LIFT", score=10.)
    turns = np.zeros(len(D))
    for i in range(1, len(D)-1):
        a = max(0, int(np.searchsorted(arc, arc[i]-step/2)))
        b = min(len(D)-1, int(np.searchsorted(arc, arc[i]+step/2)))
        u, v = D[i, :3]-D[a, :3], D[b, :3]-D[i, :3]
        den = float(np.linalg.norm(u)*np.linalg.norm(v))
        if den > 1e-12:
            turns[i] = math.degrees(math.acos(float(np.clip(u@v/den, -1, 1))))
    for i in np.flatnonzero(turns >= 45):
        near = np.flatnonzero(np.abs(arc-arc[i]) <= step/2)
        if turns[i] >= np.max(turns[near]):
            events.setdefault(int(i), dict(index=int(i), kind="SHARP_CORNER", score=1.+turns[i]/180.))
    return sorted(events.values(), key=lambda x: (-x["score"], x["index"]))


def v41_export_accuracy(rows, dense, cfg, *, step_mm=None, processed_true_dense=None,
                        knots_report=None, timer4_report=None):
    """Exact offline v2_2 spline/FK diagnostics. No COM, serial, or firmware writes."""
    from .v21_plan import resolve_planner_dir, realtime_check
    from .d1_curve import robot_curve, point_polyline_distance
    from .accuracy_audit import (evaluate_b1_spline_accuracy,
                                evaluate_b3x_vs_processed_angle, evaluate_full_file_z_min)
    from scipy.spatial import cKDTree
    step = float(cfg.get("d1_step_mm", 3.) if step_mm is None else step_mm)
    pdir = resolve_planner_dir(cfg)
    curve = robot_curve(rows, step=step, n_per_knot=20, v21_dir=pdir,
                        speed_scale=float(cfg.get("v22_speed_scale", 1.)),
                        uniform=bool(cfg.get("_force_uniform_timing", False)),
                        check_timer4=False, firmware_max_segments=int(cfg.get("firmware_max_segments", 30000)))
    if not str(curve.get("status", "")).startswith("V21_OFFLINE"):
        return dict(status="NOT_ASSESSED_EXACT_PLANNER_UNAVAILABLE", curve_status=curve.get("status"),
                    error=curve.get("error"), ik_errors=len(curve.get("errors",[])) if "errors" in curve else None)
    b1 = evaluate_b1_spline_accuracy(rows, dense, cfg, step_mm=step, n_per_knot=20, precomputed_curve=curve)
    b3 = evaluate_b3x_vs_processed_angle(rows, dense if processed_true_dense is None else processed_true_dense, cfg)
    zrep = evaluate_full_file_z_min(rows, step, cfg)
    rt = (timer4_report or {}).get("realtime_v2_1")
    if not rt:
        rt = realtime_check(rows, pdir, step_mm=step,
                            speed_scale=float(cfg.get("v22_speed_scale", 1.)),
                            firmware_max_segments=int(cfg.get("firmware_max_segments", 30000)))
    events = _v41_export_events(dense, dict(cfg, d1_step_mm=float(cfg.get("v41_reference_d1_step_mm", max(step,0.5)))))
    corners = [e["index"] for e in events if e["kind"] == "SHARP_CORNER"]
    # Discrete geometric coverage diagnostic; B1 retains its monotonic matching
    # as the acceptance metric to avoid self-crossing/retracing cross-matches.
    corner_dist = point_polyline_distance(np.asarray(dense)[corners,:3], curve["xyz"])[0] if corners else np.array([])
    transitions = [e["index"] for e in events if e["kind"] == "TOUCHDOWN_LIFT"]
    excess = []
    if transitions:
        tree = cKDTree(np.asarray(dense)[:,:3])
        xyz = np.asarray(curve["xyz"])
        _, nearest = tree.query(xyz)
        for idx in transitions:
            mask = np.abs(nearest-idx) <= 3
            if mask.any():
                lo,hi=max(0,idx-3),min(len(dense),idx+4)
                zlo,zhi=np.min(dense[lo:hi,2]),np.max(dense[lo:hi,2])
                excess.append(max(0., zlo-float(xyz[mask,2].min()), float(xyz[mask,2].max())-zhi))
    stat=lambda a: dict(p95=float(np.percentile(a,95)),max=float(np.max(a))) if len(a) else None
    return dict(status="OFFLINE_PROVISIONAL_NOT_PHYSICAL", b1=b1, b3x=b3, full_file_z=zrep,
                corner_cut_discrete_mm=stat(corner_dist), corner_count=len(corners),
                touchdown_lift_discrete_z_excess_mm=stat(excess), touchdown_lift_count=len(transitions),
                diagnostic_matching="Corner nearest polyline / transition local-nearest-index; B1 monotonic gate is authoritative",
                realtime=rt, ik_errors=0, knots=knots_report, timer4=timer4_report)


def v41_ready_rows(dense, cfg, *, processed_true_dense=None):
    """Flagged export trial with rollback on every accuracy/safety/segment gate.

    The default-false branch delegates verbatim to the old exporter. Only a
    fully checked successful candidate changes the effective d1 step to 0
    (v2_2 mixed knots). Callers must preserve this cfg for subsequent preview.
    """
    from .v21_plan import v21_ready_rows, resolve_planner_dir
    if not cfg.get("v41_xuat_chuan", False):
        return v21_ready_rows(dense, cfg)
    base_cfg = dict(cfg, v41_xuat_chuan=False, v41_reference_d1_step_mm=float(cfg.get("d1_step_mm", 3.)))
    baseline, kn0, t40 = v21_ready_rows(dense, base_cfg)
    report = dict(status="CANDIDATE_NOT_ACCEPTED", accepted=False,
                  integration="SINGLE_EXPORT_AND_EXPLICIT_OFFLINE_CALLS",
                  limitations="Composed exporter has separate planner paths outside robot_d1_export.py")
    kn_out = dict(kn0 or {})
    kn_out["v41_xuat_chuan"] = report
    try:
        D = np.asarray(dense,float)
        if D.ndim != 2 or D.shape[1] < 7 or not np.isfinite(D).all() or np.any(np.diff(D[:,6]) <= 0):
            raise ValueError("Need finite XYZ/RPY/original monotonic export time")
        before = v41_export_accuracy(baseline,D,base_cfg,processed_true_dense=processed_true_dense,
                                    knots_report=kn0,timer4_report=t40)
        report["before"] = before
        if before.get("status") != "OFFLINE_PROVISIONAL_NOT_PHYSICAL":
            return baseline,kn_out,t40
        # Unwrap rz using the nearest equivalent branch; no angle scaling.
        unwrapped = D.copy()
        unwrapped[:,5] = np.degrees(np.unwrap(np.radians(unwrapped[:,5])))
        events = _v41_export_events(unwrapped,base_cfg)
        budget = int(math.floor(max(0,len(baseline)-1)*0.03))
        extra=[]
        for event in events:
            row = unwrapped[event["index"]].copy()
            nearest = np.min(np.abs(baseline[:,6]-row[6]))
            if nearest <= 1e-9:continue
            if len(extra) >= budget:continue
            extra.append(row)
        cand = np.vstack([baseline]+([np.asarray(extra)] if extra else []))
        cand = cand[np.argsort(cand[:,6],kind="stable")]
        cand[:,5] = np.degrees(np.unwrap(np.radians(cand[:,5])))
        good = np.r_[True,np.linalg.norm(np.diff(cand[:,:3],axis=0),axis=1)>1e-10]
        cand = cand[good]
        report.update(priority_events=len(events),added_priority_knots=len(extra),extra_knot_budget=budget)
        new_cfg = dict(base_cfg,d1_step_mm=0.,v21_step_mm=0.)
        candidate,kn1,t41 = v21_ready_rows(cand,new_cfg)
        after = v41_export_accuracy(candidate,D,new_cfg,processed_true_dense=processed_true_dense,
                                   knots_report=kn1,timer4_report=t41)
        report["after"] = after
        failures=[]
        if (kn1 or {}).get("status") != "D1_KNOTS":failures.append("D1_KNOTS")
        if (t41 or {}).get("status") != "TIMER4_OK":failures.append("TIMER4_OK")
        if after.get("ik_errors") != 0:failures.append("IK")
        if after.get("status") != "OFFLINE_PROVISIONAL_NOT_PHYSICAL":
            failures.append("EXACT_SPLINE_UNAVAILABLE")
        else:
            a,b = before.get("b1",{}),after.get("b1",{})
            if a.get("status")!="OK" or b.get("status")!="OK":failures.append("B1_NOT_ASSESSED")
            else:
                for component in ("xy_mm","z_mm","axis_deg"):
                    for stat in ("p95","max"):
                        if b[component][stat]>a[component][stat]+1e-9:
                            failures.append(component+"_"+stat+"_WORSE")
                if b["z_mm"]["max"]>1.60:failures.append("B1_Z_1p60")
            b3=after.get("b3x",{})
            if b3.get("status")!="OK" or b3.get("p95",math.inf)>1 or b3.get("max",math.inf)>3:
                failures.append("B3X_1DEG_3DEG")
            old_b3=before.get("b3x",{})
            if old_b3.get("status")=="OK" and b3.get("status")=="OK":
                if b3["p95"]>old_b3["p95"]+1e-9 or b3["max"]>old_b3["max"]+1e-9:failures.append("B3X_WORSE")
            z0,z1=before.get("full_file_z",{}),after.get("full_file_z",{})
            if z1.get("status")!="OK" or not z1.get("passes_z_safety_gate",False):
                failures.append("Z_SAFETY")
            if z1.get("z_overshoot_beyond_press_max_mm",math.inf)>z0.get("z_overshoot_beyond_press_max_mm",-math.inf)+1e-9:
                failures.append("Z_OVERSHOOT_WORSE")
            if z1.get("seg_vel_max_pulse_s",math.inf)>3360:failures.append("V_MAX_3360")
            s0=before.get("realtime",{}).get("segments")
            s1=after.get("realtime",{}).get("segments")
            if s0 is None or s1 is None or s1>s0*1.03:failures.append("SEGMENTS_3PCT")
            time0=before.get("realtime",{}).get("t_viet_s")
            time1=after.get("realtime",{}).get("t_viet_s")
            if time0 is None or time1 is None or time1>time0*1.03:failures.append("WRITE_TIME_3PCT")
            for key in ("corner_cut_discrete_mm","touchdown_lift_discrete_z_excess_mm"):
                if before.get(key) and after.get(key) and after[key]["max"]>before[key]["max"]+1e-9:
                    failures.append(key+"_WORSE")
        report["gate_failures"]=failures
        if failures:
            return baseline,kn_out,t40
        report.update(status="ACCEPTED_OFFLINE_PROVISIONAL",accepted=True,effective_d1_step_mm=0.)
        cfg.update(d1_step_mm=0.,v21_step_mm=0.)
        kn_ok=dict(kn1);kn_ok["v41_xuat_chuan"]=report
        return candidate,kn_ok,t41
    except Exception as exc:
        report.update(status="EXPLICIT_ERROR_BASELINE_RETAINED",error=f"{type(exc).__name__}: {exc}")
        return baseline,kn_out,t40
