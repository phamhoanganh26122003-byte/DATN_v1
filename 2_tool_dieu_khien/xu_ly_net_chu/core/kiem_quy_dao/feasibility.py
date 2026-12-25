# -*- coding: utf-8 -*-
"""V29 V1 — Phiếu kiểm khả thi chạy robot thật (KHA_THI) dùng chuỗi v2_1 ở chế độ CHỈ ĐỌC.

Không sửa E:\\datn, không ghi .pyc vào E:\\datn (luôn giữ sys.dont_write_bytecode = True).
Mọi giá trị chưa đo vật lý đều giữ rõ nhãn PROVISIONAL.
"""
from __future__ import annotations

import importlib.util
import math
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

from ..ghep_va_sua_net.robot_d1_export import effective_max_press_with_brush, paper_plane_z_at
from .v21_plan import (
    _cached_ik,
    _call_plan_auto_cycle,
    _firmware_infos,
    _is_v22_rt,
    _load_v21_bundle,
    planner_name,
    resolve_planner_dir,
)

DEFAULT_FEASIBILITY_THRESHOLDS: Dict[str, Any] = dict(
    min_joint_margin_deg=15.0,
    min_q5_abs_deg=15.0,
    min_tip_speed_p50_mm_s=10.0,
    max_continuous_stroke_s=20.0,
    max_ink_without_dip_mm=600.0,
    min_air_clearance_mm=6.0,
    warn_if_flat_paper=True,
    warn_if_provisional_brush=True,
)


def _load_joint_limits_deg(v21_dir: Path | str) -> Tuple[np.ndarray, np.ndarray]:
    """Read Q_MIN_DO and Q_MAX_DO from v2_1/ho_tro/thong_so_robot.py read-only (no .pyc)."""
    ts_path = Path(v21_dir) / "ho_tro" / "thong_so_robot.py"
    if not ts_path.is_file():
        return (
            np.array([-170.0, 0.0, -60.0, -180.0, -120.0, -360.0], float),
            np.array([170.0, 150.0, 90.0, 180.0, 120.0, 360.0], float),
        )
    old = sys.dont_write_bytecode
    sys.dont_write_bytecode = True
    try:
        spec = importlib.util.spec_from_file_location("_v21_ts_ro_feas", ts_path)
        mod = importlib.util.module_from_spec(spec)
        assert spec and spec.loader
        spec.loader.exec_module(mod)
        qmin = np.asarray(getattr(mod, "Q_MIN_DO", [-170, 0, -60, -180, -120, -360]), float)
        qmax = np.asarray(getattr(mod, "Q_MAX_DO", [170, 150, 90, 180, 120, 360]), float)
        return qmin, qmax
    finally:
        sys.dont_write_bytecode = old


def _tilt_deg_from_rpy(rpy_deg: np.ndarray) -> np.ndarray:
    """Angle (deg) between tool +Z (pointing down at rx=180,ry=0,rz=0) and vertical down [0,0,-1]."""
    rx = np.radians(rpy_deg[:, 0])
    ry = np.radians(rpy_deg[:, 1])
    # R = Rz(rz) Ry(ry) Rx(rx) -> 3rd column z-component is cos(rx) * cos(ry); vertical down is -1
    cz = np.clip(-np.cos(rx) * np.cos(ry), -1.0, 1.0)
    return np.degrees(np.arccos(cz))


def evaluate_feasibility(
    data: np.ndarray,
    cfg: Dict[str, Any],
    step_mm: float = 2.0,
    realtime_v2_1: Optional[Dict[str, Any]] = None,
    ink_dip_report: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    """Evaluate physical robot feasibility on the exported trajectory rows using v2_1 read-only."""
    arr = np.asarray(data, float)
    v21_dir = resolve_planner_dir(cfg)
    pname = planner_name(v21_dir)
    speed_scale = float(cfg.get("v22_speed_scale", 1.0))
    uniform = bool(cfg.get("_force_uniform_timing", False))
    thr = dict(DEFAULT_FEASIBILITY_THRESHOLDS)
    thr.update(cfg.get("feasibility_thresholds") or {})

    warnings: List[str] = []
    if arr.ndim != 2 or arr.shape[1] < 6 or len(arr) < 2:
        return dict(status="INVALID_DATA", warnings=["Dữ liệu quỹ đạo không hợp lệ (< 2 dòng)."])

    # 1. Paper surface z(x, y) (flat or 3-point calibrated plane) + dry-run / z_offset
    z_off = float(cfg.get("z_offset_mm", 0.0)) + (
        float(cfg.get("dry_run_z_offset_mm", 30.0)) if bool(cfg.get("dry_run", False)) else 0.0
    )
    plane_cfg = cfg.get("paper_plane") or {}
    plane_measured = bool(plane_cfg.get("enabled", False)) and str(plane_cfg.get("status", "")).startswith("MEASURED")
    z_surf_nom = paper_plane_z_at(arr[:, 0], arr[:, 1], cfg) + z_off
    rel_z = arr[:, 2] - z_surf_nom  # < 0 is pressed into paper; > 0 is above paper

    # 2. IK + joint limits via v2_1 read-only
    ik_failed = None
    ik_jumps = None
    margins_deg: Optional[List[float]] = None
    min_margin_deg: Optional[float] = None
    worst_joint: Optional[str] = None
    q5_abs_min_deg: Optional[float] = None
    n_knots = int(len(arr))
    P_eval = arr[:, :3]
    RPY_eval = arr[:, 3:6]
    d1_knot_dts: Optional[np.ndarray] = None
    timing_mode = (realtime_v2_1 or {}).get("timing_mode", "UNIFORM_V21")
    limiting_joint = (realtime_v2_1 or {}).get("limiting_joint")
    d1_dt_min = (realtime_v2_1 or {}).get("d1_dt_min")
    d1_dt_p50 = (realtime_v2_1 or {}).get("d1_dt_p50")
    d1_dt_max = (realtime_v2_1 or {}).get("d1_dt_max")
    vmax_pulse_s = (realtime_v2_1 or {}).get("vmax_pulse_s")
    amax_pulse_s2 = (realtime_v2_1 or {}).get("amax_pulse_s2")

    bundle = _load_v21_bundle(v21_dir)
    if bundle is not None:
        tq, rt, sig = bundle["tq"], bundle["rt"], bundle["sig"]
        try:
            dd = tq.tao_d1_theo_buoc(arr[:, :3], arr[:, 3:6], list(range(1, len(arr) + 1)), float(step_mm))
            P_eval = np.asarray(dd["P"], float)
            RPY_eval = np.asarray(dd["RPY"], float)
            n_knots = int(len(P_eval))
            z_surf_eval = paper_plane_z_at(P_eval[:, 0], P_eval[:, 1], cfg) + z_off
            rel_z = P_eval[:, 2] - z_surf_eval
            Q, err, jumps = _cached_ik(tq, P_eval, RPY_eval, tq.Q_NHA, sig)
            ik_failed = int(len(err))
            ik_jumps = int(len(jumps))
            if not err and len(Q):
                qmin, qmax = _load_joint_limits_deg(v21_dir)
                qdeg = np.degrees(np.asarray(Q, float))
                m_vec = np.minimum(qdeg - qmin, qmax - qdeg).min(axis=0)
                margins_deg = [round(float(x), 2) for x in m_vec]
                j_idx = int(np.argmin(m_vec))
                min_margin_deg = round(float(m_vec[j_idx]), 2)
                worst_joint = f"q{j_idx + 1}"
                q5_abs_min_deg = round(float(np.abs(qdeg[:, 4]).min()), 2)
                if _is_v22_rt(rt) and not jumps:
                    try:
                        info_fw = _firmware_infos(
                            rt,
                            firmware_max_segments=int(cfg.get("firmware_max_segments", 30000)),
                            tach_file_theo_su_kien=bool(cfg.get("tach_file_theo_su_kien", False)),
                        )["FIRMWARE_INFO"]
                        plan_v22 = _call_plan_auto_cycle(
                            rt, qdeg, info_fw, speed_scale=speed_scale, uniform=uniform,
                        )
                        dts = plan_v22.get("d1_knot_dts")
                        if dts is not None and len(dts) == max(n_knots - 1, 0):
                            d1_knot_dts = np.asarray(dts, float)
                        timing_mode = plan_v22.get("timing_mode", timing_mode)
                        limiting_joint = plan_v22.get("limiting_joint", limiting_joint)
                        d1_dt_min = round(float(plan_v22.get("d1_dt_min", np.min(dts))), 4) if dts is not None and len(dts) else d1_dt_min
                        d1_dt_p50 = round(float(plan_v22.get("d1_dt_p50", np.median(dts))), 4) if dts is not None and len(dts) else d1_dt_p50
                        d1_dt_max = round(float(plan_v22.get("d1_dt_max", np.max(dts))), 4) if dts is not None and len(dts) else d1_dt_max
                        if "vmax" in plan_v22:
                            vmax_pulse_s = round(float(np.max(plan_v22["vmax"])), 1)
                        if "amax" in plan_v22:
                            amax_pulse_s2 = round(float(np.max(plan_v22["amax"])), 1)
                    except Exception:
                        pass
        except Exception as exc:
            warnings.append(f"LỖI KIỂM IK/D1: {type(exc).__name__}: {exc}")

    # 3. Tip speed p10/p50/p90 from real per-interval d1 Δt (v2_2 non-uniform or v2_1 uniform)
    chords = np.linalg.norm(np.diff(P_eval, axis=0), axis=1)
    t_viet_s = None
    dt_real_s = None
    if realtime_v2_1 and realtime_v2_1.get("t_viet_s"):
        t_viet_s = float(realtime_v2_1["t_viet_s"])
        dt_real_s = t_viet_s / max(n_knots - 1, 1)
    elif d1_knot_dts is not None and len(d1_knot_dts):
        t_viet_s = float(np.sum(d1_knot_dts))
        dt_real_s = t_viet_s / max(n_knots - 1, 1)
    elif arr.shape[1] > 6 and float(arr[-1, 6] - arr[0, 6]) > 1e-6:
        t_viet_s = float(arr[-1, 6] - arr[0, 6])
        dt_real_s = t_viet_s / max(n_knots - 1, 1)

    if len(chords) and d1_knot_dts is not None and len(d1_knot_dts) == len(chords):
        valid_m = chords >= 0.25 * float(step_mm)
        if not valid_m.any():
            valid_m = np.ones(len(chords), dtype=bool)
        v_arr = chords[valid_m] / np.maximum(d1_knot_dts[valid_m], 1e-6)
        v_p10 = round(float(np.percentile(v_arr, 10)), 2)
        v_p50 = round(float(np.percentile(v_arr, 50)), 2)
        v_p90 = round(float(np.percentile(v_arr, 90)), 2)
        if d1_dt_min is None:
            d1_dt_min = round(float(np.min(d1_knot_dts)), 4)
        if d1_dt_p50 is None:
            d1_dt_p50 = round(float(np.median(d1_knot_dts)), 4)
        if d1_dt_max is None:
            d1_dt_max = round(float(np.max(d1_knot_dts)), 4)
    elif dt_real_s and dt_real_s > 1e-9 and len(chords):
        # Exclude tiny remainder chord at very start/end from p10/p50/p90 if it's < 0.25*step
        valid_c = chords[chords >= 0.25 * float(step_mm)] if (chords >= 0.25 * float(step_mm)).any() else chords
        v_arr = valid_c / dt_real_s
        v_p10 = round(float(np.percentile(v_arr, 10)), 2)
        v_p50 = round(float(np.percentile(v_arr, 50)), 2)
        v_p90 = round(float(np.percentile(v_arr, 90)), 2)
        if d1_dt_min is None:
            d1_dt_min = round(float(dt_real_s), 4)
        if d1_dt_p50 is None:
            d1_dt_p50 = round(float(dt_real_s), 4)
        if d1_dt_max is None:
            d1_dt_max = round(float(dt_real_s), 4)
    else:
        v_p10 = v_p50 = v_p90 = None

    # 4. On-paper continuous stroke stats + total ink length
    # Exclude ink-dip points (outside sheet / near ink well) from on-paper stroke length
    on_mask = rel_z < -0.01
    if bool(cfg.get("ink_dip_enabled", False)) and cfg.get("ink_well_xy_mm"):
        wx, wy = float(cfg["ink_well_xy_mm"][0]), float(cfg["ink_well_xy_mm"][1])
        near_well = np.hypot(P_eval[:, 0] - wx, P_eval[:, 1] - wy) < 18.0
        on_mask = on_mask & (~near_well)

    run_lens: List[float] = []
    run_segs: List[int] = []
    run_durs: List[float] = []
    cur_l, cur_n, cur_t = 0.0, 0, 0.0
    use_nu_dt = (d1_knot_dts is not None and len(d1_knot_dts) == len(chords))
    for i in range(len(chords)):
        if on_mask[i] and on_mask[i + 1]:
            cur_l += float(chords[i])
            cur_n += 1
            cur_t += float(d1_knot_dts[i]) if use_nu_dt else (float(dt_real_s) if dt_real_s else 0.0)
        else:
            if cur_n > 0:
                run_lens.append(cur_l)
                run_segs.append(cur_n)
                run_durs.append(cur_t)
                cur_l, cur_n, cur_t = 0.0, 0, 0.0
    if cur_n > 0:
        run_lens.append(cur_l)
        run_segs.append(cur_n)
        run_durs.append(cur_t)

    total_ink_mm = round(float(sum(run_lens)), 1)
    max_stroke_mm = round(float(max(run_lens)), 1) if run_lens else 0.0
    max_stroke_s = round(float(max(run_durs)), 2) if (run_durs and (use_nu_dt or dt_real_s)) else None

    # 5. Minimum air clearance above (possibly tilted) paper plane
    # Check peak clearance of every pen-up travel interval between two pen-down runs, AND min air clearance of cruise knots
    travel_peaks: List[float] = []
    i = 0
    n_p = len(rel_z)
    while i < n_p:
        if on_mask[i]:
            i += 1
            continue
        g0 = i
        while i < n_p and not on_mask[i]:
            i += 1
        g1 = i
        if g0 > 0 and g1 < n_p:
            # Genuine pen-up travel between two strokes
            travel_peaks.append(float(np.max(rel_z[g0:g1])))
    min_air_clearance_mm = round(float(min(travel_peaks)), 2) if travel_peaks else (
        round(float(np.max(rel_z)), 2) if (~on_mask).any() else 0.0
    )

    # 6. Press max vs effective brush/ferrule limit (V6 R5)
    tilts = _tilt_deg_from_rpy(RPY_eval)
    max_tilt_deg = round(float(tilts[on_mask].max()), 2) if on_mask.any() else round(float(tilts.max()), 2)
    press_vals = -rel_z[on_mask] if on_mask.any() else np.zeros(1)
    press_max_mm = round(float(press_vals.max()), 3)
    press_p50_mm = round(float(np.percentile(press_vals, 50)), 3)
    press_p95_mm = round(float(np.percentile(press_vals, 95)), 3)

    hair_mm = float(cfg.get("brush_hair_length_mm", 40.0))
    ferrule_min_req = float(cfg.get("ferrule_clearance_mm", 12.0))
    eff_limit_at_max_tilt = round(float(effective_max_press_with_brush(cfg, max_tilt_deg)), 3)
    if on_mask.any():
        ferrule_clear_arr = hair_mm * np.cos(np.radians(tilts[on_mask])) - press_vals
        ferrule_min_actual = round(float(ferrule_clear_arr.min()), 2)
        per_pt_lim = np.array([effective_max_press_with_brush(cfg, float(th)) for th in tilts[on_mask]])
        press_over_limit_count = int(np.sum(press_vals > per_pt_lim + 0.05))
    else:
        ferrule_min_actual = round(hair_mm, 2)
        press_over_limit_count = 0

    # 7. Assemble threshold-driven warnings
    if ik_failed and ik_failed > 0:
        warnings.append(f"NGHIÊM TRỌNG: có {ik_failed} điểm IK lỗi.")
    if ik_jumps and ik_jumps > 0:
        warnings.append(f"NGHIÊM TRỌNG: có {ik_jumps} điểm nhảy nghiệm IK.")
    if min_margin_deg is not None and min_margin_deg < float(thr["min_joint_margin_deg"]):
        warnings.append(
            f"CẢNH BÁO biên khớp nhỏ: {worst_joint} còn {min_margin_deg}° (< ngưỡng {thr['min_joint_margin_deg']}°)."
        )
    if q5_abs_min_deg is not None and q5_abs_min_deg < float(thr["min_q5_abs_deg"]):
        warnings.append(
            f"CẢNH BÁO gần kỳ dị cổ tay: |q5|_min = {q5_abs_min_deg}° (< ngưỡng {thr['min_q5_abs_deg']}°)."
        )
    if v_p50 is not None and v_p50 < float(thr["min_tip_speed_p50_mm_s"]):
        warnings.append(
            f"CẢNH BÁO tốc độ đầu bút chậm (R1): p50 = {v_p50} mm/s (< ngưỡng {thr['min_tip_speed_p50_mm_s']} mm/s, "
            f"Δt chung v2_1 = {dt_real_s:.3f} s) — nguy cơ loang mực nếu giữ lâu trên giấy."
        )
    if max_stroke_s is not None and max_stroke_s > float(thr["max_continuous_stroke_s"]):
        warnings.append(
            f"CẢNH BÁO nét liên tục lâu trên giấy (R1): dài nhất {max_stroke_mm} mm mất {max_stroke_s} s "
            f"(> ngưỡng {thr['max_continuous_stroke_s']} s)."
        )
    dip_on = bool(cfg.get("ink_dip_enabled", False))
    dip_count = int((ink_dip_report or {}).get("dip_count", 0))
    if (not dip_on) and total_ink_mm > float(thr["max_ink_without_dip_mm"]):
        warnings.append(
            f"CẢNH BÁO không chấm mực (R2): tổng nét trên giấy {total_ink_mm} mm "
            f"(> ngưỡng {thr['max_ink_without_dip_mm']} mm) mà ink_dip_enabled=False (PROVISIONAL)."
        )
    if travel_peaks and min_air_clearance_mm < float(thr["min_air_clearance_mm"]):
        warnings.append(
            f"CẢNH BÁO khoảng hở trên không nhỏ (R4): min = {min_air_clearance_mm} mm "
            f"(< ngưỡng {thr['min_air_clearance_mm']} mm so với mặt giấy)."
        )
    if press_over_limit_count > 0 or press_max_mm > eff_limit_at_max_tilt + 0.05:
        warnings.append(
            f"CẢNH BÁO vượt giới hạn độ ấn/ferrule (R5): ấn max {press_max_mm} mm > giới hạn hiệu dụng "
            f"{eff_limit_at_max_tilt} mm (lông {hair_mm} mm, an toàn ferrule {ferrule_min_req} mm, nghiêng max {max_tilt_deg}°)."
        )
    if ferrule_min_actual < ferrule_min_req - 0.05:
        warnings.append(
            f"CẢNH BÁO ferrule gần giấy (R5): khoảng hở ferrule min = {ferrule_min_actual} mm < {ferrule_min_req} mm."
        )
    if bool(thr.get("warn_if_flat_paper", True)) and not plane_measured:
        warnings.append(
            "LƯU Ý mặt giấy chưa đo 3 điểm (R4, PROVISIONAL): đang giả định phẳng 1 mốc Z — chạy tools\\do_mat_giay_3_diem.py trước khi viết thật."
        )
    if bool(thr.get("warn_if_provisional_brush", True)) and "PROVISIONAL" in str(cfg.get("brush_geometry_status", "PROVISIONAL")):
        warnings.append(
            f"LƯU Ý thông số ngòi bút PROVISIONAL (R5): hair={hair_mm} mm, ferrule_clearance={ferrule_min_req} mm — cần đo bút thật."
        )

    hard_fail = bool((ik_failed or 0) > 0 or (ik_jumps or 0) > 0 or press_over_limit_count > 0)
    status = "KHONG_DAT" if hard_fail else ("DAT_CO_CANH_BAO" if warnings else "DAT")

    return dict(
        status=status,
        model_status=f"OFFLINE_{pname.upper()}_READONLY_PROVISIONAL",
        planner_name=pname,
        timing_mode=timing_mode,
        limiting_joint=limiting_joint,
        speed_scale=round(float(speed_scale), 3),
        step_mm=float(step_mm),
        n_d1_knots=n_knots,
        ik_failed_count=ik_failed,
        ik_jump_count=ik_jumps,
        joint_min_margin_deg=margins_deg,
        joint_min_margin_overall_deg=min_margin_deg,
        joint_min_margin_worst=worst_joint,
        q5_abs_min_deg=q5_abs_min_deg,
        dt_real_s=round(float(dt_real_s), 4) if dt_real_s else None,
        d1_dt_min=d1_dt_min,
        d1_dt_p50=d1_dt_p50,
        d1_dt_max=d1_dt_max,
        vmax_pulse_s=vmax_pulse_s,
        amax_pulse_s2=amax_pulse_s2,
        t_viet_s=round(float(t_viet_s), 2) if t_viet_s else None,
        tip_speed_p10_mm_s=v_p10,
        tip_speed_p50_mm_s=v_p50,
        tip_speed_p90_mm_s=v_p90,
        pen_down_strokes=len(run_lens),
        max_continuous_stroke_mm=max_stroke_mm,
        max_continuous_stroke_s=max_stroke_s,
        total_ink_length_mm=total_ink_mm,
        min_air_clearance_mm=min_air_clearance_mm,
        press_p50_mm=press_p50_mm,
        press_p95_mm=press_p95_mm,
        press_max_mm=press_max_mm,
        z_min_mm=round(float(P_eval[:, 2].min()), 3),
        effective_press_limit_mm=eff_limit_at_max_tilt,
        press_over_limit_count=press_over_limit_count,
        max_tilt_deg=max_tilt_deg,
        brush_hair_length_mm=hair_mm,
        ferrule_clearance_required_mm=ferrule_min_req,
        ferrule_min_clearance_mm=ferrule_min_actual,
        paper_plane_status="MEASURED_3_POINTS" if plane_measured else "FLAT_ASSUMED_PROVISIONAL",
        ink_dip_enabled=dip_on,
        ink_dip_count=dip_count,
        thresholds=thr,
        warning_count=len(warnings),
        warnings=warnings,
    )


def feasibility_sheet_rows(
    rep: Optional[Dict[str, Any]],
    accuracy_b1: Optional[Dict[str, Any]] = None,
    accuracy_b345: Optional[Dict[str, Any]] = None,
    angle_filter_info: Optional[Dict[str, Any]] = None,
    shave_report: Optional[Dict[str, Any]] = None,
    accuracy_b3x: Optional[Dict[str, Any]] = None,
    control_params: Optional[Dict[str, Any]] = None,
    full_file_z_min: Optional[Dict[str, Any]] = None,
    local_z_cap: Optional[Dict[str, Any]] = None,
    tracking_denoise: Optional[List[Dict[str, Any]]] = None,
) -> List[List[Any]]:
    """Format feasibility report + V31 accuracy audit (B1–B5, B3x, user control params) for Excel sheet 'KHA_THI'."""
    if not rep:
        return []
    m_str = (
        " / ".join(f"q{i+1}={v}°" for i, v in enumerate(rep["joint_min_margin_deg"]))
        if rep.get("joint_min_margin_deg")
        else "N/A"
    )
    pname_r = rep.get("planner_name", "v2_1")
    dt_desc = (
        f"Δt min/p50/max = {rep.get('d1_dt_min')}/{rep.get('d1_dt_p50')}/{rep.get('d1_dt_max')} s · khớp nghẽn={rep.get('limiting_joint')} · {rep.get('timing_mode')}"
        if rep.get("d1_dt_min") is not None else f"Δt thật {pname_r} = {rep.get('dt_real_s')} s/nút"
    )
    rows: List[List[Any]] = [
        [f"Hạng mục kiểm khả thi & độ chính xác (KHA_THI — V32 / {pname_r})", f"Giá trị đo ({pname_r} offline)", "Ngưỡng / Giới hạn", "Ghi chú / Trạng thái"],
        ["Trạng thái tổng hợp", rep.get("status"), "DAT / DAT_CO_CANH_BAO", rep.get("model_status")],
        ["Bước nội suy d1 / số nút", f"{rep.get('step_mm')} mm / {rep.get('n_d1_knots')} nút", "D1_KNOTS", f"Planner: {pname_r} ({rep.get('timing_mode')})"],
        ["IK lỗi / nhảy nghiệm", f"{rep.get('ik_failed_count')} / {rep.get('ik_jump_count')}", "0 / 0", f"Dùng {pname_r} chỉ đọc"],
        ["Biên khớp còn lại nhỏ nhất (q1..q6)", m_str, f"≥ {(rep.get('thresholds') or {}).get('min_joint_margin_deg')}°", f"Nhỏ nhất: {rep.get('joint_min_margin_worst')} = {rep.get('joint_min_margin_overall_deg')}°"],
        ["|q5| nhỏ nhất (tránh kỳ dị cổ tay)", f"{rep.get('q5_abs_min_deg')}°", f"≥ {(rep.get('thresholds') or {}).get('min_q5_abs_deg')}°", ""],
        ["Tốc độ đầu bút p10 / p50 / p90 (mm/s)", f"{rep.get('tip_speed_p10_mm_s')} / {rep.get('tip_speed_p50_mm_s')} / {rep.get('tip_speed_p90_mm_s')}", f"Tự động ({pname_r})", dt_desc],
        ["Nét liên tục dài nhất trên giấy", f"{rep.get('max_continuous_stroke_mm')} mm ({rep.get('max_continuous_stroke_s')} s)", f"≤ {(rep.get('thresholds') or {}).get('max_continuous_stroke_s')} s", f"Tổng {rep.get('pen_down_strokes')} lần đặt bút"],
        ["Tổng chiều dài nét trên giấy", f"{rep.get('total_ink_length_mm')} mm", f"≤ {(rep.get('thresholds') or {}).get('max_ink_without_dip_mm')} mm nếu không chấm mực", f"Chấm mực: {'BẬT (' + str(rep.get('ink_dip_count')) + ' lần)' if rep.get('ink_dip_enabled') else 'TẮT (PROVISIONAL)'}"],
        ["Khoảng hở trên không nhỏ nhất", f"{rep.get('min_air_clearance_mm')} mm", f"≥ {(rep.get('thresholds') or {}).get('min_air_clearance_mm')} mm", f"Mặt giấy: {rep.get('paper_plane_status')}"],
        ["Độ ấn p50 / p95 / max (mm) · z_min", f"{rep.get('press_p50_mm')} / {rep.get('press_p95_mm')} / {rep.get('press_max_mm')} mm · z_min={rep.get('z_min_mm')} mm", f"≤ {rep.get('effective_press_limit_mm')} mm", f"Vượt ngưỡng: {rep.get('press_over_limit_count')} điểm"],
        ["Hình học ngòi & ferrule (R5)", f"Lông {rep.get('brush_hair_length_mm')} mm · nghiêng max {rep.get('max_tilt_deg')}° · hở ferrule min {rep.get('ferrule_min_clearance_mm')} mm", f"ferrule ≥ {rep.get('ferrule_clearance_required_mm')} mm", "PROVISIONAL tới khi đo bút thật"],
    ]
    # V31 Việc 2: user control parameters
    cp = control_params or rep.get("control_params") or {}
    if cp:
        rows.append([
            "Thông số điều khiển người dùng (V31)",
            f"Cỡ chữ={cp.get('letter_height_mm')} mm (thực={cp.get('body_height_median_mm')} mm) · khoảng chữ={cp.get('gap_mm')} mm · khoảng dòng={cp.get('line_gap_mm')} mm · tâm giấy={cp.get('letter_center_robot_mm')} mm · tỷ lệ ấn={cp.get('press_scale')} (trần {cp.get('z_press_cap_mm')} mm)",
            "Cấm tự co khi cỡ > 0",
            str(cp.get("size_status", "")),
        ])
    # V31 Việc 1: true video angle lock (k=1.0) & minimal anti-plunge sigma
    af = angle_filter_info or rep.get("angle_filter") or {}
    sh = shave_report or rep.get("shave_report") or {}
    if af:
        rows.append([
            "Khóa góc thật video (V31 Việc 1)",
            f"{af.get('level', 'V31_K100')} (k={af.get('tilt_keep', 1.0)}, σ={af.get('axis_sigma_mm', 0.0)} mm, vb=0.0)",
            "k = 1,0 bắt buộc · σ tối thiểu chống vọt lố Z",
            str(af.get("reason", "")),
        ])
    b3x = accuracy_b3x or rep.get("accuracy_b3x") or {}
    if b3x.get("status") == "OK":
        adj_note = ""
        if b3x.get("adjusted_samples"):
            adj_note = (
                f" | chỉnh 2a-2c ({b3x.get('adjusted_samples')} nút): "
                f"{b3x.get('adjusted_p50')}/{b3x.get('adjusted_p95')}/{b3x.get('adjusted_max')}°"
                f" | giữ nguyên ({b3x.get('untouched_samples')} nút): "
                f"{b3x.get('untouched_p50')}/{b3x.get('untouched_p95')}/{b3x.get('untouched_max')}°"
            )
        rows.append([
            "B3x — Góc xuất tại nút d1 vs góc đã xử lý (p50/p95/max)",
            f"{b3x.get('p50')} / {b3x.get('p95')} / {b3x.get('max')}°{adj_note}",
            "Giữ nguyên k=1,0 · σ=0,0",
            f"Tổng {b3x.get('samples')} nút trên giấy",
        ])
    ffz = full_file_z_min or rep.get("full_file_z_min") or {}
    if ffz.get("status") == "OK":
        rows.append([
            "Cổng an toàn Z toàn file v2_1 (d + d1 + d2)",
            f"z_min={ffz.get('z_min_full_mm')} mm (d={ffz.get('z_min_phase_d_mm')}, d1={ffz.get('z_min_phase_d1_mm')}, d2={ffz.get('z_min_phase_d2_mm')}) · vọt lố={ffz.get('z_overshoot_beyond_press_max_mm')} mm",
            f"vọt lố ≤ 1,60 mm (ngưỡng z ≥ {ffz.get('z_safety_limit_mm')} mm)",
            ("ĐẠT" if ffz.get("passes_z_safety_gate") else "KHÔNG ĐẠT") + f" · sâu nhất tại {ffz.get('worst_phase')}",
        ])
    td = tracking_denoise if tracking_denoise is not None else rep.get("tracking_denoise")
    if td is not None:
        n_td = len(td)
        td_toks = sorted({str(x.get("token", "?")) for x in td}) if n_td else []
        rows.append([
            "Khử nhiễu góc ArUco mất bám (2b — SLERP)",
            f"{n_td} đoạn nhiễu" + (f" ({', '.join(td_toks)})" if td_toks else " (không có)"),
            "Chỉ xử lý đoạn TRACKING_LOST / SINGLE / reproj>2px",
            "Giữ nguyên mọi đoạn bám tốt",
        ])
    zc = local_z_cap or rep.get("local_z_cap") or {}
    if zc:
        rows.append([
            "Giới hạn tốc độ đổi góc cục bộ (2c)",
            f"{zc.get('n_capped_segments', 0)} đoạn · {zc.get('capped_length_mm', 0.0)}/{zc.get('total_on_paper_mm', 0.0)} mm ({round(100.0 * float(zc.get('capped_frac', 0.0)), 1)}%)",
            "Chỉ kẹp cục bộ khi B1 Z > 1,6 mm",
            f"rate_min={zc.get('min_rate_cap_deg_per_mm')} °/mm · B1 Z={zc.get('b1_z_max_mm')} mm",
        ])
    rows.append([
        "Bo góc trên giấy bắt buộc (V30/V31)",
        f"lệch XY={sh.get('paper_dev_max_mm', 0.0)} mm · lệch ấn={sh.get('press_dev_max_mm', 0.0)} mm (chạm giấy={bool(sh.get('pen_down_touched', False))})",
        "0,0 mm (không bo trên giấy)",
        str(sh.get("status", "KHONG_DUNG")),
    ])
    # V30 Part B: B1–B5 accuracy metrics
    b1 = accuracy_b1 or rep.get("accuracy_b1") or {}
    if b1.get("status") == "OK":
        xy, zm, ax = b1["xy_mm"], b1["z_mm"], b1["axis_deg"]
        wxy = b1.get("worst_xy") or {}
        wz = b1.get("worst_z") or {}
        b2 = b1.get("b2_sim_vs_b1") or {}
        rows.append([
            "B1 — Lệch spline bậc 5 XY trên giấy (p50/p95/max)",
            f"{xy['p50']} / {xy['p95']} / {xy['max']} mm",
            "p95 ≤ 0,10 mm · max ≤ 0,30 mm",
            f"Lớn nhất tại chữ '{wxy.get('letter')}' nét {wxy.get('stroke_no')} ({wxy.get('corner_type')})",
        ])
        rows.append([
            "B1 — Lệch spline bậc 5 Z/độ ấn (p50/p95/max)",
            f"{zm['p50']} / {zm['p95']} / {zm['max']} mm",
            "max ≤ 0,20 mm",
            f"Lớn nhất tại chữ '{wz.get('letter')}' nét {wz.get('stroke_no')} ({wz.get('corner_type')})",
        ])
        rows.append([
            "B1 — Lệch spline bậc 5 trục bút (p50/p95/max)",
            f"{ax['p50']} / {ax['p95']} / {ax['max']}°",
            "max ≤ 0,50°",
            f"Lấy mẫu n_per_knot={b1.get('n_per_knot')} ({b1.get('on_paper_samples')} mẫu trên giấy)",
        ])
        rows.append([
            "B2 — Sai khác Mô phỏng vs đường thực B1",
            f"XYZ={b2.get('max_xyz_diff_mm')} mm · trục={b2.get('max_axis_diff_deg')}°",
            "0 mm / 0°",
            str(b2.get("status", "")),
        ])
    b1opt = rep.get("b1_opt_3mm") or {}
    if b1opt:
        bb, ba = b1opt.get("b1_before") or {}, b1opt.get("b1_after") or {}
        if bb.get("xy") and ba.get("xy"):
            rows.append([
                "B1 (PA-B) — Căn pha cầu bay 3 mm (trước → sau)",
                f"XY max {bb['xy']['max']} → {ba['xy']['max']} mm · Z max {bb['z']['max']} → {ba['z']['max']} mm · đoạn {b1opt.get('segs_before')} → {b1opt.get('segs_after')}",
                "0,0 mm biến dạng trên giấy",
                "ÁP DỤNG" if b1opt.get("adopted") else "GIỮ GỐC (gốc đã tối ưu hơn)",
            ])
    b345 = accuracy_b345 or rep.get("accuracy_b345") or {}
    if b345.get("status") == "OK":
        b3 = b345.get("b3_tilt_vs_video_deg") or {}
        b4v = b345.get("b4_hit_vs_video_mm") or {}
        b4i = b345.get("b4_hit_vs_ink_centerline_mm") or {}
        if b3:
            rows.append([
                "B3 — Lệch góc trục bút vs video SE(3) (p50/p95/max)",
                f"{b3.get('p50')} / {b3.get('p95')} / {b3.get('max')}°",
                "Càng nhỏ càng sát video",
                f"Đo trên {b3.get('samples')} mẫu sau toàn bộ lọc + FK v2_1",
            ])
        if b4v:
            rows.append([
                "B4 — Lệch điểm chạm mực vs video (quy cỡ gốc, p50/p95/max)",
                f"{b4v.get('p50')} / {b4v.get('p95')} / {b4v.get('max')} mm",
                "Không kéo về skeleton",
                f"vs tâm vết mực: {b4i.get('p50')}/{b4i.get('p95')}/{b4i.get('max')} mm" if b4i else "",
            ])
        rows.append([
            "B5 — Chất lượng vết mực mô phỏng (IoU / wMAE)",
            f"IoU = {b345.get('b5_iou_mean')} · wMAE = {b345.get('b5_wmae_mm_mean')} mm",
            "Giữ nguyên / không xấu đi",
            "Mô hình lực nhấn → bề rộng (PROVISIONAL)",
        ])

    rows.append(["Số cảnh báo", rep.get("warning_count"), "0", "Xem danh sách cảnh báo bên dưới"])
    for idx, w in enumerate(rep.get("warnings") or [], 1):
        rows.append([f"CẢNH BÁO {idx}", w, "", ""])
    return rows


def feasibility_log_line(rep: Optional[Dict[str, Any]]) -> str:
    """Compact summary for console/log output including V30 B1–B5 accuracy metrics."""
    if not rep:
        return "KHA_THI: N/A"
    m_min = rep.get("joint_min_margin_overall_deg")
    w_j = rep.get("joint_min_margin_worst") or "?"
    pname_l = rep.get("planner_name") or "v2_1"
    dt_l = (
        f"dt={rep.get('d1_dt_min')}/{rep.get('d1_dt_p50')}/{rep.get('d1_dt_max')}s,{rep.get('limiting_joint')}"
        if rep.get("d1_dt_min") is not None else f"dt={rep.get('dt_real_s')}s"
    )
    v_l = (
        f"v_tip={rep.get('tip_speed_p10_mm_s')}/{rep.get('tip_speed_p50_mm_s')}/{rep.get('tip_speed_p90_mm_s')} mm/s"
        if rep.get("tip_speed_p10_mm_s") is not None else f"v_tip p50={rep.get('tip_speed_p50_mm_s')} mm/s"
    )
    base = (
        f"KHA_THI[{rep.get('status')},{pname_l}]: IK={rep.get('ik_failed_count')}/{rep.get('ik_jump_count')} | "
        f"biên_min={w_j}:{m_min}° | |q5|={rep.get('q5_abs_min_deg')}° | "
        f"{v_l} ({dt_l}) | "
        f"tổng_mực={rep.get('total_ink_length_mm')}mm (chấm={rep.get('ink_dip_count')}) | "
        f"hở_bay={rep.get('min_air_clearance_mm')}mm | "
        f"ấn_max={rep.get('press_max_mm')}/{rep.get('effective_press_limit_mm')}mm (z_min={rep.get('z_min_mm')}mm) | "
        f"cảnh_báo={rep.get('warning_count')}"
    )
    b1 = rep.get("accuracy_b1") or {}
    b3x = rep.get("accuracy_b3x") or {}
    b345 = rep.get("accuracy_b345") or {}
    af = rep.get("angle_filter") or {}
    sh = rep.get("shave_report") or {}
    extra = []
    if af:
        extra.append(f"góc={af.get('level')}(k={af.get('tilt_keep')},σ={af.get('axis_sigma_mm')})")
    if b3x.get("status") == "OK":
        if b3x.get("adjusted_samples"):
            extra.append(
                f"B3x[all={b3x.get('p50')}/{b3x.get('p95')}/{b3x.get('max')}° "
                f"2a2c={b3x.get('adjusted_p50')}/{b3x.get('adjusted_p95')}/{b3x.get('adjusted_max')}°({b3x.get('adjusted_samples')}) "
                f"raw={b3x.get('untouched_p50')}/{b3x.get('untouched_p95')}/{b3x.get('untouched_max')}°({b3x.get('untouched_samples')})]"
            )
        else:
            extra.append(f"B3x[góc_xử_lý={b3x.get('p50')}/{b3x.get('p95')}/{b3x.get('max')}°]")
    ffz = rep.get("full_file_z_min") or {}
    if ffz.get("status") == "OK":
        extra.append(
            f"Z_full={ffz.get('z_min_full_mm')}mm(d={ffz.get('z_min_phase_d_mm')},d1={ffz.get('z_min_phase_d1_mm')},d2={ffz.get('z_min_phase_d2_mm')},"
            f"ov={ffz.get('z_overshoot_beyond_press_max_mm')}mm,GATE={'OK' if ffz.get('passes_z_safety_gate') else 'FAIL'})"
        )
    zc = rep.get("local_z_cap") or {}
    if zc and zc.get("n_capped_segments", 0) > 0:
        extra.append(f"2c={zc.get('n_capped_segments')}seg/{zc.get('capped_length_mm')}mm")
    if sh and (sh.get("paper_dev_max_mm") or 0) > 0:
        extra.append(f"shave_xy={sh.get('paper_dev_max_mm')}mm")
    if b1.get("status") == "OK":
        xy, zm, ax = b1["xy_mm"], b1["z_mm"], b1["axis_deg"]
        b2 = b1.get("b2_sim_vs_b1") or {}
        wxy = b1.get("worst_xy") or {}
        extra.append(
            f"B1[XY={xy['p50']}/{xy['p95']}/{xy['max']}mm@{wxy.get('letter')}({wxy.get('corner_type')}) "
            f"Z={zm['p95']}/{zm['max']}mm AX={ax['p95']}/{ax['max']}°] "
            f"B2[sim-B1={b2.get('max_xyz_diff_mm')}mm/{b2.get('max_axis_diff_deg')}°]"
        )
    b1opt = rep.get("b1_opt_3mm") or {}
    if b1opt and (b1opt.get("b1_before") or {}).get("xy") and (b1opt.get("b1_after") or {}).get("xy"):
        bb, ba = b1opt["b1_before"], b1opt["b1_after"]
        tag = "AP_DUNG" if b1opt.get("adopted") else "GIU_GOC"
        extra.append(
            f"B1_PA3mm[{tag}: XYmax {bb['xy']['max']}->{ba['xy']['max']} Zmax {bb['z']['max']}->{ba['z']['max']} seg {b1opt.get('segs_before')}->{b1opt.get('segs_after')}]"
        )
    if b345.get("status") == "OK":
        b3 = b345.get("b3_tilt_vs_video_deg") or {}
        b4v = b345.get("b4_hit_vs_video_mm") or {}
        b4i = b345.get("b4_hit_vs_ink_centerline_mm") or {}
        if b3:
            extra.append(f"B3[góc_vid={b3.get('p50')}/{b3.get('p95')}/{b3.get('max')}°]")
        if b4v:
            extra.append(f"B4[hit_vid={b4v.get('p50')}/{b4v.get('p95')}mm hit_mực={b4i.get('p50')}/{b4i.get('p95')}mm]" if b4i else f"B4[hit_vid={b4v.get('p50')}/{b4v.get('p95')}mm]")
        if b345.get("b5_wmae_mm_mean") is not None:
            extra.append(f"B5[IoU={b345.get('b5_iou_mean')} wMAE={b345.get('b5_wmae_mm_mean')}mm]")
    return base + (" | " + " | ".join(extra) if extra else "")
