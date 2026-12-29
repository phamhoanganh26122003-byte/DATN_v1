"""Audited causal pose engine; video-independent, no runner side effects."""
from __future__ import annotations
import json, math, time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple
import cv2
import numpy as np
from ..tu_the_but import tim_tem_giai_pnp as pm
from ..tu_the_but.loc_kalman_se3 import CausalSE3Filter, FILTER_LABEL
from ..tu_the_but import tu_chinh_vi_tri_tem as ls
from ..tu_the_but import goi_y_do_sau as dp
import threading
from ..doc_video.doc_video import sha256_file

FILTERED_COLUMNS = (
    "filter_status", "filter_innovation_mm", "filter_innovation_deg",
    "x_filt_mm", "y_filt_mm", "z_filt_mm", "qx_filt", "qy_filt", "qz_filt", "qw_filt",
    "roll_filt_deg", "pitch_filt_deg", "yaw_filt_deg",
    "tip_x_filt_mm", "tip_y_filt_mm", "tip_z_filt_mm",
    "x_rel_filt_mm", "y_rel_filt_mm", "z_rel_filt_mm",
    "roll_rel_filt_deg", "pitch_rel_filt_deg", "yaw_rel_filt_deg",
    "tip_x_rel_filt_mm", "tip_y_rel_filt_mm", "tip_z_rel_filt_mm",
)

class CausalStreamingPoseProcessor:
    """Strictly causal frame-by-frame 6-DOF marker pose processor (zero future-frame dependencies)."""

    def __init__(
        self,
        geom_path: Path,
        cal_path: Path,
        mech_path: Path,
        detector_mode: str = "baseline",
        low_latency: bool = False,
        min_marker_perimeter_px: Optional[float] = 60.0,
        pose_filter: bool = True,
        layout_selfcal: bool = False,
        layout_warmup_frames: int = 150,
    ) -> None:
        self.detector_mode = str(detector_mode)
        self.low_latency = bool(low_latency)
        # Native-pixel candidate floor for upscaled fallback passes (see detect_24face_profiled).
        self.min_marker_perimeter_px = None if min_marker_perimeter_px is None else float(min_marker_perimeter_px)
        # Causal SE(3) filter: a separate DERIVED channel; raw measured pose columns are never altered.
        self.pose_filter = CausalSE3Filter() if pose_filter else None
        # Session layout self-calibration (live warm-up): collect multi-face DIRECT frames, calibrate in a
        # background thread, switch only if the two-fold holdout gate accepts (see layout_selfcal.py).
        # Single-marker depth MAP with a causal prior from recent multi-face frames (core/do_the_but_tu_video/depth_prior.py).
        self.single_marker_depth_prior = True
        self._last_multi_t: Optional[float] = None
        self.layout_selfcal = bool(layout_selfcal)
        self.layout_warmup_frames = int(layout_warmup_frames)
        self.layout_state = "COLLECTING" if self.layout_selfcal else "CAD_FIXED"
        self.layout_frames: List[Tuple[int, Dict[int, np.ndarray]]] = []
        self.layout_result: Optional[Dict[str, Any]] = None
        self.layout_switch_frame_id: Optional[int] = None
        self._layout_thread: Optional[threading.Thread] = None
        self._layout_box: Dict[str, Any] = {}
        self.geom_path = geom_path
        self.geom_sha256 = sha256_file(geom_path)
        geom_meta = json.loads(geom_path.read_text("utf-8"))
        self.valid_ids = {int(x) for x in geom_meta["valid_ids"]}
        self.geometry_version = f"RPY_24_Face_Compact_D9_FROZEN_SHA_{self.geom_sha256[:8]}"
        self.layout_version = f"CAD_SHA_{self.geom_sha256[:8]}"

        cal_meta = json.loads(cal_path.read_text("utf-8"))
        self.K = np.asarray(cal_meta["camera_matrix"], dtype=np.float64)
        self.dist = np.asarray(cal_meta["dist_coeffs"], dtype=np.float64)
        self.calibration_status = str(cal_meta.get("calibration_status", "PROVISIONAL_CALIBRATION"))

        mech = json.loads(mech_path.read_text("utf-8"))
        self.tcp_offset = np.asarray(mech["tcp_rigid_offset"], dtype=np.float64).reshape(3)
        self.tip_offset = np.asarray(mech["nominal_tip_offset"], dtype=np.float64).reshape(3)
        # Read the selected run configuration; old snapshots remain replayable.
        # User dimensions do not constitute pivot or bristle-flex calibration.
        self.bristle_length_mm = float(mech.get("brush_bristle_length_mm", mech["L3"]))
        self.marker_base_to_tip_mm = float(mech.get("marker_base_to_tip_mm", -self.tip_offset[2]))
        if (not np.isfinite(self.tcp_offset).all() or not np.isfinite(self.tip_offset).all()
            or not np.allclose(self.tcp_offset[:2], 0) or not np.allclose(self.tip_offset[:2], 0)
            or self.tcp_offset[2] >= 0 or self.tip_offset[2] >= 0
            or not math.isfinite(self.bristle_length_mm) or not math.isfinite(self.marker_base_to_tip_mm)
            or not 0 < self.bristle_length_mm <= self.marker_base_to_tip_mm
            or not math.isclose(self.marker_base_to_tip_mm, -self.tip_offset[2], abs_tol=1e-6)
            or not math.isclose(float(mech["L2"]), self.marker_base_to_tip_mm, abs_tol=1e-6)
            or not math.isclose(float(mech["L3"]), self.bristle_length_mm, abs_tol=1e-6)):
            raise ValueError(f"Unexpected mechanical offsets: tcp={self.tcp_offset}, tip={self.tip_offset}")

        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        dparams = cv2.aruco.DetectorParameters()
        dparams.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        dparams.minMarkerPerimeterRate = 0.012
        self.det_subpix = cv2.aruco.ArucoDetector(dictionary, dparams)

        p_soft = cv2.aruco.DetectorParameters()
        p_soft.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        p_soft.cornerRefinementWinSize = 5
        p_soft.adaptiveThreshWinSizeMin = 5
        p_soft.adaptiveThreshWinSizeMax = 39 if self.detector_mode == "sharpness_roi" else 33
        p_soft.adaptiveThreshWinSizeStep = (10 if self.low_latency else 6) if self.detector_mode == "sharpness_roi" else 7
        p_soft.adaptiveThreshConstant = 5.5 if self.detector_mode == "sharpness_roi" else 6.0
        p_soft.minMarkerPerimeterRate = 0.011 if self.detector_mode == "sharpness_roi" else 0.015
        p_soft.polygonalApproxAccuracyRate = 0.055 if self.detector_mode == "sharpness_roi" else 0.048
        p_soft.perspectiveRemovePixelPerCell = 8
        if self.detector_mode == "sharpness_roi":
            p_soft.errorCorrectionRate = 0.7
        self.det_soft = cv2.aruco.ArucoDetector(dictionary, p_soft)

        self.clahe = cv2.createCLAHE(clipLimit=2.4 if self.detector_mode == "sharpness_roi" else 2.2, tileGridSize=(8, 8))
        self.pattern_val = pm.PatternValidator(self.valid_ids)
        self.solver = pm.PolyhedralPoseSolver(geom_path, max_reproj_px=5.5, max_omega_deg_s=520.0)

        self.prev_gray: Optional[np.ndarray] = None
        self.prev_frame_id: Optional[int] = None
        self.prev_pts: Optional[int] = None
        self.prev_valid_det: Dict[int, np.ndarray] = {}
        self.anchor_frame_id: Optional[int] = None
        self.anchor_source: Optional[str] = None
        self.last_prior_roi: Optional[Tuple[int, int, int, int]] = None
        self.last_det_time_s: Optional[float] = None
        self.last_pattern_metrics: Dict[int, Dict[str, Any]] = {}
        self.last_flow_pattern_metrics: Dict[int, Dict[str, Any]] = {}
        self.flow_age: int = 0
        self.lost_streak: int = 0
        self.T_ref: Optional[np.ndarray] = None
        self.T_ref_inv: Optional[np.ndarray] = None
        self.ref_fid: Optional[int] = None
        self.prev_q_cam: Optional[np.ndarray] = None
        self.prev_q_rel: Optional[np.ndarray] = None
        self.prev_eul_cam: Optional[Tuple[float, float, float]] = None
        self.prev_eul_rel: Optional[Tuple[float, float, float]] = None
        self._prev_q_filt: Optional[np.ndarray] = None
        self._prev_eul_filt: Optional[Tuple[float, float, float]] = None
        self._prev_eul_rel_filt: Optional[Tuple[float, float, float]] = None
        self._warmup_cv()

    def _warmup_cv(self) -> None:
        """Warm up OpenCV ArUco/IPPE/LM kernels once at init to avoid first-frame ~1s latency spikes."""
        try:
            dummy_g = np.zeros((128, 128), dtype=np.uint8)
            self.det_subpix.detectMarkers(dummy_g)
            self.det_soft.detectMarkers(dummy_g)
            obj4 = np.array([[-5., 5., 0.], [5., 5., 0.], [5., -5., 0.], [-5., -5., 0.]], dtype=np.float64)
            img4 = np.array([[600., 500.], [640., 500.], [640., 540.], [600., 540.]], dtype=np.float64)
            ok, rvs, tvs, _ = cv2.solvePnPGeneric(obj4, img4, self.K, self.dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if ok and rvs:
                cv2.solvePnPRefineLM(obj4.reshape(-1, 1, 3), img4.reshape(-1, 1, 2), self.K, self.dist, rvs[0].copy(), tvs[0].copy())
            obj8 = np.array([
                [-5., 5., 0.], [5., 5., 0.], [5., -5., 0.], [-5., -5., 0.],
                [-5., 5., 10.], [5., 5., 10.], [5., -5., 10.], [-5., -5., 10.],
            ], dtype=np.float64)
            img8, _ = cv2.projectPoints(obj8, np.zeros((3, 1)), np.array([[0.], [0.], [350.]]), self.K, self.dist)
            img8 = img8.reshape(-1, 2).astype(np.float64)
            cv2.solvePnP(obj8, img8, self.K, self.dist, flags=cv2.SOLVEPNP_EPNP)
            cv2.solvePnP(obj8, img8, self.K, self.dist, flags=cv2.SOLVEPNP_SQPNP)
        except Exception:
            pass

    def _filtered_columns(self, t_s: float, T_ck: Optional[np.ndarray], status: str, reproj_px: float) -> Dict[str, Any]:
        """DERIVED causal filter channel. Never overwrites measured columns; NaN when no measurement/outlier."""
        cols: Dict[str, Any] = {k: math.nan for k in FILTERED_COLUMNS}
        if self.pose_filter is None:
            cols["filter_status"] = "FILTER_DISABLED"
            return cols
        res = self.pose_filter.step(t_s, T_ck, status, reproj_px)
        cols["filter_status"] = res["status"]
        cols["filter_innovation_mm"] = round(res["innov_mm"], 4) if math.isfinite(res["innov_mm"]) else math.nan
        cols["filter_innovation_deg"] = round(res["innov_deg"], 4) if math.isfinite(res["innov_deg"]) else math.nan
        Tf = res["T"]
        if Tf is None:
            return cols
        q = pm.rotation_matrix_to_quaternion(Tf[:3, :3])
        if self._prev_q_filt is not None and float(np.dot(q, self._prev_q_filt)) < 0.0:
            q = -q
        self._prev_q_filt = q
        r_, p_, y_, _ = pm.rot_to_zyx_euler_deg(Tf[:3, :3], self._prev_eul_filt)
        self._prev_eul_filt = (r_, p_, y_)
        tip = Tf[:3, :3] @ self.tip_offset + Tf[:3, 3]
        cols.update({
            "x_filt_mm": round(float(Tf[0, 3]), 4), "y_filt_mm": round(float(Tf[1, 3]), 4), "z_filt_mm": round(float(Tf[2, 3]), 4),
            "qx_filt": round(float(q[0]), 6), "qy_filt": round(float(q[1]), 6), "qz_filt": round(float(q[2]), 6), "qw_filt": round(float(q[3]), 6),
            "roll_filt_deg": round(r_, 4), "pitch_filt_deg": round(p_, 4), "yaw_filt_deg": round(y_, 4),
            "tip_x_filt_mm": round(float(tip[0]), 4), "tip_y_filt_mm": round(float(tip[1]), 4), "tip_z_filt_mm": round(float(tip[2]), 4),
        })
        if self.T_ref_inv is not None:
            Tr = self.T_ref_inv @ Tf
            Tr[:3, :3] = pm.project_to_so3(Tr[:3, :3])
            rr, pr_, yr, _ = pm.rot_to_zyx_euler_deg(Tr[:3, :3], self._prev_eul_rel_filt)
            self._prev_eul_rel_filt = (rr, pr_, yr)
            tip_r = Tr[:3, :3] @ self.tip_offset + Tr[:3, 3]
            cols.update({
                "x_rel_filt_mm": round(float(Tr[0, 3]), 4), "y_rel_filt_mm": round(float(Tr[1, 3]), 4), "z_rel_filt_mm": round(float(Tr[2, 3]), 4),
                "roll_rel_filt_deg": round(rr, 4), "pitch_rel_filt_deg": round(pr_, 4), "yaw_rel_filt_deg": round(yr, 4),
                "tip_x_rel_filt_mm": round(float(tip_r[0]), 4), "tip_y_rel_filt_mm": round(float(tip_r[1]), 4), "tip_z_rel_filt_mm": round(float(tip_r[2]), 4),
            })
        return cols

    def _layout_poll(self, fid: int) -> None:
        """Apply a finished background calibration at a frame boundary (before this frame's detection)."""
        if self.layout_state != "CALIBRATING" or self._layout_thread is None or self._layout_thread.is_alive():
            return
        res = self._layout_box.get("result") or {"accepted": False, "reason": "CALIBRATION_THREAD_NO_RESULT"}
        self.layout_result = res
        if res.get("accepted"):
            ls.apply_layout(self.solver, res)
            self.layout_version = f"SESSION_SELFCAL_{res['layout_id']}"
            self.layout_state = "SESSION_SELFCAL_ACTIVE"
            self.layout_switch_frame_id = int(fid)
        else:
            self.layout_state = "CAD_KEPT_SELFCAL_REJECTED"

    def _layout_collect(self, fid: int, pose_res: Dict[str, Any], det2d: Dict[int, np.ndarray]) -> None:
        if self.layout_state != "COLLECTING" or pose_res.get("pose_status") != "DIRECT_MULTI_MARKER":
            return
        used = [int(m) for m in pose_res.get("visible_ids", []) if int(m) in det2d]
        if len(used) < 2:
            return
        self.layout_frames.append((int(fid), {m: det2d[m].copy() for m in used}))
        if len(self.layout_frames) >= self.layout_warmup_frames:
            frames = list(self.layout_frames)
            box = self._layout_box

            def work() -> None:
                try:
                    box["result"] = ls.calibrate_session_layout(self.solver, self.K, self.dist, frames)
                except Exception as exc:  # recorded, CAD stays active
                    box["result"] = {"accepted": False, "reason": f"CALIBRATION_FAILED: {type(exc).__name__}: {exc}"}

            self.layout_state = "CALIBRATING"
            self._layout_thread = threading.Thread(target=work, daemon=True, name="layout-selfcal")
            self._layout_thread.start()

    def finish_layout(self, timeout_s: float = 60.0) -> Optional[Dict[str, Any]]:
        """End of stream: wait for a running calibration so the manifest records its outcome."""
        if self._layout_thread is not None and self._layout_thread.is_alive():
            self._layout_thread.join(timeout=timeout_s)
        if self.layout_state == "CALIBRATING" and self._layout_thread is not None and not self._layout_thread.is_alive():
            self.layout_result = self._layout_box.get("result")
            self.layout_state = "CALIBRATION_FINISHED_AFTER_STREAM_NOT_APPLIED"
        return self.layout_result

    def _single_marker_depth_map(self, t_s: float, pose_res: Dict[str, Any], det2d: Dict[int, np.ndarray]) -> Dict[str, Any]:
        """Causal MAP depth fusion for DIRECT_SINGLE_MARKER frames (prior = CV prediction after multi-face frames)."""
        info: Dict[str, Any] = {"pose_estimator": "PNP", "depth_prior_shift_mm": math.nan, "sigma_z_post_mm": math.nan}
        st = pose_res.get("pose_status")
        if pose_res.get("ok") and st == "DIRECT_MULTI_MARKER":
            self._last_multi_t = float(t_s)
            return info
        if (not self.single_marker_depth_prior or not pose_res.get("ok") or st != "DIRECT_SINGLE_MARKER"
                or self.pose_filter is None or self._last_multi_t is None or (t_s - self._last_multi_t) > 0.30):
            return info
        mids = [int(m) for m in pose_res.get("visible_ids", []) if int(m) in det2d]
        if len(mids) != 1:
            return info
        T_prior = self.pose_filter.predict(t_s)
        if T_prior is None:
            return info
        m = mids[0]
        res = dp.map_refine_with_prior(np.asarray(pose_res["T_camera_marker"], dtype=np.float64), self.solver.corners3d_body[m],
                                       det2d[m], self.K, self.dist, T_prior)
        if res is None:
            return info
        T = res["T"]
        pose_res["T_camera_marker"] = T
        pose_res["reprojection_error_px"] = round(res["reproj_px"], 4)
        self.solver.prev_valid_T = T.copy()
        self.solver.prev_valid_q = pm.rotation_matrix_to_quaternion(T[:3, :3])
        info.update(pose_estimator=dp.ESTIMATOR_LABEL, depth_prior_shift_mm=round(res["depth_shift_mm"], 4),
                    sigma_z_post_mm=round(res["sigma_z_post_mm"], 4) if math.isfinite(res["sigma_z_post_mm"]) else math.nan)
        return info

    def _reset_flow_state(self) -> None:
        self.prev_valid_det = {}
        self.anchor_frame_id = None
        self.anchor_source = None
        self.flow_age = 0

    def process_frame(
        self,
        frame_pkt: Dict[str, Any],
        queue_depth: int = 0,
        dropped_before: int = 0,
        frame_enqueued_mono_s: Optional[float] = None,
        timestamp_origin: str = "OFFLINE_STREAM_DECODE",
    ) -> Tuple[Dict[str, Any], Optional[np.ndarray], Dict[int, np.ndarray]]:
        proc_start_s = time.perf_counter()
        enqueued_s = proc_start_s if frame_enqueued_mono_s is None else float(frame_enqueued_mono_s)
        queue_wait_ms = max(0.0, (proc_start_s - enqueued_s) * 1000.0)

        fid = int(frame_pkt["frame_id"])
        if self.layout_selfcal:
            self._layout_poll(fid)
        pts_cur = frame_pkt["pts"]
        t_s = float(frame_pkt["timestamp_s"])
        bgr = frame_pkt["bgr"]
        read_ms = float(frame_pkt.get("read_decode_ms", 0.0))

        prev_fid = self.prev_frame_id
        prev_pts = self.prev_pts
        source_frames_elapsed = (fid - prev_fid) if prev_fid is not None else 0
        pts_delta = (int(pts_cur) - int(prev_pts)) if (prev_pts is not None and pts_cur is not None) else None
        is_consecutive = (prev_fid is not None and source_frames_elapsed == 1)

        # Reset Optical Flow state whenever frame IDs are non-consecutive (dropped frames).
        # Preserve prior ROI across short realtime frame skips so dynamic_roi stays active.
        roi_for_detect = self.last_prior_roi
        if prev_fid is not None and not is_consecutive:
            self._reset_flow_state()
            if self.last_det_time_s is None or (t_s - self.last_det_time_s) > 0.40 or self.lost_streak >= 5:
                self.last_prior_roi = None
                roi_for_detect = None
            elif self.last_prior_roi is not None:
                gh, gw = bgr.shape[:2]
                extra_pad = min(140, 30 * min(max(0, source_frames_elapsed - 1), 5))
                rx0, ry0, rx1, ry1 = self.last_prior_roi
                roi_for_detect = (
                    max(0, rx0 - extra_pad),
                    max(0, ry0 - extra_pad),
                    min(gw, rx1 + extra_pad),
                    min(gh, ry1 + extra_pad),
                )

        # 1. Grayscale + Profiled 24-face detection
        t_det0 = time.perf_counter()
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        det2d, id_counts, clean_src, det_diag = pm.detect_24face_profiled(
            gray,
            self.det_subpix,
            self.clahe,
            self.pattern_val,
            self.valid_ids,
            det_soft=self.det_soft,
            prior_roi=roi_for_detect,
            detector_mode=self.detector_mode,
            frame_id=fid,
            full_recheck_interval=15,
            low_latency=self.low_latency,
            lost_streak=self.lost_streak,
            min_marker_perimeter_px=self.min_marker_perimeter_px,
        )
        sub_t = det_diag["timings_ms"]
        sub_a = det_diag["activations"]
        self.last_pattern_metrics = dict(det_diag.get("pattern_metrics") or {})
        self.last_direct_detections = {m: c.copy() for m, c in det2d.items()}
        self.last_direct_sources = dict(clean_src)
        if det2d:
            self.lost_streak = 0
            self.last_det_time_s = t_s
            pts_u = np.vstack(list(det2d.values()))
            gh, gw = gray.shape[:2]
            roi_pad = 175 if self.detector_mode in ("c1_dynamic_roi", "c2_roi_gated", "sharpness_roi") else 220
            self.last_prior_roi = (
                max(0, int(np.min(pts_u[:, 0])) - roi_pad),
                max(0, int(np.min(pts_u[:, 1])) - roi_pad),
                min(gw, int(np.max(pts_u[:, 0])) + roi_pad),
                min(gh, int(np.max(pts_u[:, 1])) + roi_pad),
            )
        else:
            self.lost_streak += 1
            if self.lost_streak >= 5:
                self.last_prior_roi = None
                self.last_det_time_s = None
        detect_ms = (time.perf_counter() - t_det0) * 1000.0

        # 2. Causal Pose Recovery (Direct -> Optical Flow PnP only on consecutive frame -> TRACKING_LOST)
        t_pnp0 = time.perf_counter()
        pose_res, dropped_ids = pm.robust_24face_pnp(det2d, self.solver, self.K, self.dist, t_s, id_counts=id_counts)
        pure_pnp_ms = (time.perf_counter() - t_pnp0) * 1000.0
        if self.layout_selfcal:
            self._layout_collect(fid, pose_res, det2d)
        depth_info = self._single_marker_depth_map(t_s, pose_res, det2d)
        self.last_dropped_ids = list(dropped_ids)
        self.last_flow_pattern_metrics = {}
        flow_ms = 0.0
        fb_err_px = math.nan
        cur_age = 0
        used_det = dict(det2d)
        meas_src = "NONE"
        row_anchor_fid: Optional[int] = None
        row_anchor_src: str = "NONE"

        if pose_res["ok"]:
            used_srcs = {clean_src.get(m, "NATIVE_1X") for m in pose_res["visible_ids"]}
            meas_src = "+".join(sorted(used_srcs))
            uset = set(pose_res["visible_ids"])
            self.prev_valid_det = {m: det2d[m].copy() for m in uset if m in det2d}
            self.anchor_frame_id = fid
            self.anchor_source = str(pose_res["pose_status"])
            self.flow_age = 0
            row_anchor_fid = fid
            row_anchor_src = self.anchor_source
        elif (
            is_consecutive
            and self.prev_gray is not None
            and self.prev_valid_det
            and self.anchor_frame_id is not None
            and self.anchor_source in ("DIRECT_MULTI_MARKER", "DIRECT_SINGLE_MARKER")
            and self.flow_age < 3
            and self.solver.prev_valid_T is not None
        ):
            t_fl0 = time.perf_counter()
            tracked: Dict[int, np.ndarray] = {}
            fb_vals: List[float] = []
            for mid, pts_p in self.prev_valid_det.items():
                tr = pm.track_pyrlk_fb(self.prev_gray, gray, pts_p, max_fb_px=1.5)
                if tr is not None:
                    pts_n, fb_v = tr
                    pv_f = self.pattern_val.assess(gray, pts_n, mid)
                    if pv_f["valid"] and float(pv_f.get("border_black_fraction", 0.0)) >= 0.78:
                        tracked[mid] = pts_n
                        self.last_flow_pattern_metrics[mid] = pv_f
                        fb_vals.append(fb_v)
            flow_ms = (time.perf_counter() - t_fl0) * 1000.0
            if len(tracked) >= 2:
                mids_t = sorted(tracked.keys())
                obj_t = np.vstack([self.solver.corners3d_body[m] for m in mids_t])
                img_t = np.vstack([tracked[m] for m in mids_t])
                rv0, tv0 = pm.T_to_rt(self.solver.prev_valid_T)
                ok_it, rv_it, tv_it = cv2.solvePnP(
                    obj_t, img_t, self.K, self.dist, rvec=rv0, tvec=tv0,
                    useExtrinsicGuess=True, flags=cv2.SOLVEPNP_ITERATIVE,
                )
                if ok_it and float(tv_it[2, 0]) > 60.0:
                    pr_t, _ = cv2.projectPoints(obj_t.reshape(-1, 1, 3), rv_it, tv_it, self.K, self.dist)
                    err_t = float(np.mean(np.linalg.norm(pr_t.reshape(-1, 2) - img_t, axis=1)))
                    T_cand = pm.rt_to_T(rv_it, tv_it)
                    rot_step = pm.geodesic_angle_deg(T_cand[:3, :3], self.solver.prev_valid_T[:3, :3])
                    pos_step = float(np.linalg.norm(T_cand[:3, 3] - self.solver.prev_valid_T[:3, 3]))
                    if err_t <= 4.0 and rot_step <= 18.0 and pos_step <= 20.0:
                        self.solver.prev_valid_T = T_cand.copy()
                        self.solver.prev_valid_q = pm.rotation_matrix_to_quaternion(T_cand[:3, :3])
                        self.solver.prev_valid_time_s = t_s
                        self.solver.last_committed_status = "OPTICAL_FLOW_PNP"
                        self.flow_age += 1
                        cur_age = self.flow_age
                        fb_err_px = max(fb_vals) if fb_vals else math.nan
                        meas_src = "OPTICAL_FLOW_PYRLK"
                        row_anchor_fid = self.anchor_frame_id
                        row_anchor_src = str(self.anchor_source)
                        pose_res = {
                            "ok": True,
                            "pose_status": "OPTICAL_FLOW_PNP",
                            "visible_ids": mids_t,
                            "T_camera_marker": T_cand,
                            "reprojection_error_px": round(err_t, 4),
                        }
                        used_det = tracked
                        self.prev_valid_det = {m: c.copy() for m, c in tracked.items()}
            elif len(tracked) == 1 and self.flow_age < 2 and max(fb_vals) <= 1.0:
                mid_t = next(iter(tracked))
                eval_f = self.solver.evaluate_single_marker_hypotheses(
                    mid_t, tracked[mid_t], self.K, self.dist, t_s,
                    prev_T=self.solver.prev_valid_T, prev_time_s=self.solver.prev_valid_time_s,
                )
                if eval_f.get("ok"):
                    ch = eval_f["chosen"]
                    if (
                        math.isfinite(ch["rot_prev_deg"]) and ch["rot_prev_deg"] <= 15.0
                        and math.isfinite(ch["pos_prev_mm"]) and ch["pos_prev_mm"] <= 15.0
                        and ch["reproj_px"] <= 3.8
                    ):
                        T_cand = ch["T_cb"]
                        self.solver.prev_valid_T = T_cand.copy()
                        self.solver.prev_valid_q = pm.rotation_matrix_to_quaternion(T_cand[:3, :3])
                        self.solver.prev_valid_time_s = t_s
                        self.solver.last_committed_status = "OPTICAL_FLOW_PNP"
                        self.flow_age += 1
                        cur_age = self.flow_age
                        fb_err_px = max(fb_vals)
                        meas_src = "OPTICAL_FLOW_PYRLK"
                        row_anchor_fid = self.anchor_frame_id
                        row_anchor_src = str(self.anchor_source)
                        pose_res = {
                            "ok": True,
                            "pose_status": "OPTICAL_FLOW_PNP",
                            "visible_ids": [mid_t],
                            "T_camera_marker": T_cand,
                            "reprojection_error_px": round(float(ch["reproj_px"]), 4),
                            "dual_hypotheses": eval_f,
                        }
                        used_det = tracked
                        self.prev_valid_det = {mid_t: tracked[mid_t].copy()}
            if not pose_res["ok"]:
                # CRITICAL FIX: clear stale corners BEFORE advancing prev_gray!
                self._reset_flow_state()
                cur_age = 0
        else:
            # Non-consecutive gap, cold start, or flow age limit reached: ensure zero stale flow corners!
            self._reset_flow_state()
            if prev_fid is not None and not is_consecutive and not pose_res["ok"]:
                pose_res["reason"] = f"NON_CONSECUTIVE_FRAME_RESET_GAP_{source_frames_elapsed}"

        self.prev_gray = gray
        self.prev_frame_id = fid
        self.prev_pts = int(pts_cur) if pts_cur is not None else None

        # 3. Camera/reference poses and the nominal offsets loaded from configuration.
        st = str(pose_res.get("pose_status", "TRACKING_LOST"))
        T_ck: Optional[np.ndarray] = None
        if pose_res.get("ok") and pose_res.get("T_camera_marker") is not None:
            T_ck = np.asarray(pose_res["T_camera_marker"], dtype=np.float64).copy()
            T_ck[:3, :3] = pm.project_to_so3(T_ck[:3, :3])
            if self.T_ref is None and st == "DIRECT_MULTI_MARKER":
                self.T_ref = T_ck.copy()
                self.T_ref_inv = np.linalg.inv(self.T_ref)
                self.ref_fid = fid

            qc = pm.rotation_matrix_to_quaternion(T_ck[:3, :3])
            if self.prev_q_cam is not None and float(np.dot(qc, self.prev_q_cam)) < 0.0:
                qc = -qc
            self.prev_q_cam = qc
            rc, pc, yc, _ = pm.rot_to_zyx_euler_deg(T_ck[:3, :3], self.prev_eul_cam)
            self.prev_eul_cam = (rc, pc, yc)

            tcp_cam = T_ck[:3, :3] @ self.tcp_offset + T_ck[:3, 3]
            tip_cam = T_ck[:3, :3] @ self.tip_offset + T_ck[:3, 3]

            if self.T_ref_inv is not None:
                T_rk = np.eye(4, dtype=np.float64) if fid == self.ref_fid else (self.T_ref_inv @ T_ck)
                T_rk[:3, :3] = pm.project_to_so3(T_rk[:3, :3])
                qr = np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64) if fid == self.ref_fid else pm.rotation_matrix_to_quaternion(T_rk[:3, :3])
                if self.prev_q_rel is not None and float(np.dot(qr, self.prev_q_rel)) < 0.0:
                    qr = -qr
                self.prev_q_rel = qr
                rr, pr, yr = (0.0, 0.0, 0.0) if fid == self.ref_fid else pm.rot_to_zyx_euler_deg(T_rk[:3, :3], self.prev_eul_rel)[:3]
                self.prev_eul_rel = (rr, pr, yr)
                tcp_rel = T_rk[:3, :3] @ self.tcp_offset + T_rk[:3, 3]
                tip_rel = T_rk[:3, :3] @ self.tip_offset + T_rk[:3, 3]
            else:
                T_rk = None
                qr = np.array([math.nan, math.nan, math.nan, math.nan])
                rr = pr = yr = math.nan
                tcp_rel = np.array([math.nan, math.nan, math.nan])
                tip_rel = np.array([math.nan, math.nan, math.nan])

            pose_vals = {
                "x_mm": round(float(T_ck[0, 3]), 4),
                "y_mm": round(float(T_ck[1, 3]), 4),
                "z_mm": round(float(T_ck[2, 3]), 4),
                "roll_deg": round(rc, 4),
                "pitch_deg": round(pc, 4),
                "yaw_deg": round(yc, 4),
                "qx": round(float(qc[0]), 6),
                "qy": round(float(qc[1]), 6),
                "qz": round(float(qc[2]), 6),
                "qw": round(float(qc[3]), 6),
                "x_rel_mm": round(float(T_rk[0, 3]), 4) if T_rk is not None else math.nan,
                "y_rel_mm": round(float(T_rk[1, 3]), 4) if T_rk is not None else math.nan,
                "z_rel_mm": round(float(T_rk[2, 3]), 4) if T_rk is not None else math.nan,
                "roll_rel_deg": round(rr, 4) if math.isfinite(rr) else math.nan,
                "pitch_rel_deg": round(pr, 4) if math.isfinite(pr) else math.nan,
                "yaw_rel_deg": round(yr, 4) if math.isfinite(yr) else math.nan,
                "qx_rel": round(float(qr[0]), 6) if math.isfinite(qr[0]) else math.nan,
                "qy_rel": round(float(qr[1]), 6) if math.isfinite(qr[1]) else math.nan,
                "qz_rel": round(float(qr[2]), 6) if math.isfinite(qr[2]) else math.nan,
                "qw_rel": round(float(qr[3]), 6) if math.isfinite(qr[3]) else math.nan,
                "tcp_x_cam_mm": round(float(tcp_cam[0]), 4),
                "tcp_y_cam_mm": round(float(tcp_cam[1]), 4),
                "tcp_z_cam_mm": round(float(tcp_cam[2]), 4),
                "tip_x_cam_mm": round(float(tip_cam[0]), 4),
                "tip_y_cam_mm": round(float(tip_cam[1]), 4),
                "tip_z_cam_mm": round(float(tip_cam[2]), 4),
                "tcp_x_rel_mm": round(float(tcp_rel[0]), 4) if math.isfinite(tcp_rel[0]) else math.nan,
                "tcp_y_rel_mm": round(float(tcp_rel[1]), 4) if math.isfinite(tcp_rel[1]) else math.nan,
                "tcp_z_rel_mm": round(float(tcp_rel[2]), 4) if math.isfinite(tcp_rel[2]) else math.nan,
                "tip_x_rel_mm": round(float(tip_rel[0]), 4) if math.isfinite(tip_rel[0]) else math.nan,
                "tip_y_rel_mm": round(float(tip_rel[1]), 4) if math.isfinite(tip_rel[1]) else math.nan,
                "tip_z_rel_mm": round(float(tip_rel[2]), 4) if math.isfinite(tip_rel[2]) else math.nan,
            }
        else:
            nan_keys = (
                "x_mm", "y_mm", "z_mm", "roll_deg", "pitch_deg", "yaw_deg", "qx", "qy", "qz", "qw",
                "x_rel_mm", "y_rel_mm", "z_rel_mm", "roll_rel_deg", "pitch_rel_deg", "yaw_rel_deg", "qx_rel", "qy_rel", "qz_rel", "qw_rel",
                "tcp_x_cam_mm", "tcp_y_cam_mm", "tcp_z_cam_mm", "tip_x_cam_mm", "tip_y_cam_mm", "tip_z_cam_mm",
                "tcp_x_rel_mm", "tcp_y_rel_mm", "tcp_z_rel_mm", "tip_x_rel_mm", "tip_y_rel_mm", "tip_z_rel_mm",
            )
            pose_vals = {k: math.nan for k in nan_keys}

        pose_vals.update(self._filtered_columns(t_s, T_ck, st, float(pose_res.get("reprojection_error_px", math.nan))))

        result_ready_s = time.perf_counter()
        pnp_ms = (result_ready_s - t_pnp0) * 1000.0
        processing_wall_ms = (result_ready_s - proc_start_s) * 1000.0
        result_age_ms = (result_ready_s - enqueued_s) * 1000.0
        inst_fps = 1000.0 / max(processing_wall_ms, 1e-3)
        vis_ids = list(pose_res.get("visible_ids", []))
        rep_px = float(pose_res.get("reprojection_error_px", math.nan))
        dual_info = pose_res.get("dual_hypotheses")
        self.last_dual_hypotheses = dual_info

        row = {
            "frame_id": fid,
            "previous_frame_id": prev_fid if prev_fid is not None else "",
            "anchor_frame_id": row_anchor_fid if row_anchor_fid is not None else "",
            "anchor_source": row_anchor_src,
            "source_frames_elapsed": source_frames_elapsed if prev_fid is not None else 0,
            "pts": pts_cur,
            "pts_delta_from_prev": pts_delta if pts_delta is not None else "",
            "time_base": frame_pkt["time_base"],
            "timestamp_s": round(t_s, 9),
            "timestamp_origin": timestamp_origin,
            "t_enqueued_mono_s": round(enqueued_s, 6),
            "t_proc_start_mono_s": round(proc_start_s, 6),
            "t_result_ready_mono_s": round(result_ready_s, 6),
            **pose_vals,
            "pose_status": st,
            "measurement_source": meas_src,
            "used_marker_ids": ";".join(str(x) for x in vis_ids) if vis_ids else "NONE",
            "reprojection_error_px": round(rep_px, 4) if math.isfinite(rep_px) else math.nan,
            "flow_fb_error_px": round(fb_err_px, 5) if math.isfinite(fb_err_px) else math.nan,
            "tracking_age": cur_age,
            "dual_hyp_count": len(dual_info.get("hypotheses", [])) if dual_info else 0,
            "dual_selected_branch": dual_info.get("selected_index") if (dual_info and dual_info.get("selected_index") is not None) else "",
            "dual_score_margin": dual_info.get("score_margin", math.nan) if dual_info else math.nan,
            "dual_ambiguous": bool(dual_info.get("ambiguous", False)) if dual_info else False,
            "dual_reason": str(dual_info.get("reason", "")) if dual_info else str(pose_res.get("reason", "")),
            "pnp_combos_tried": int(pose_res.get("combos_tried", 0)),
            "pnp_search_budget_exhausted": bool(pose_res.get("search_budget_exhausted", False)),
            "read_decode_ms": round(read_ms, 3),
            "detect_ms": round(detect_ms, 3),
            "native_full_ms": sub_t["native_full_ms"],
            "dynamic_roi_ms": sub_t["dynamic_roi_ms"],
            "roi_crop_ms": sub_t["roi_crop_ms"],
            "clahe_ms": sub_t["clahe_ms"],
            "upscale_ms": sub_t["upscale_ms"],
            "clahe_detect_ms": sub_t["clahe_detect_ms"],
            "soft_fallback_ms": sub_t["soft_fallback_ms"],
            "pattern_val_ms": sub_t["pattern_val_ms"],
            "act_native_full": sub_a["native_full"],
            "act_dynamic_roi": sub_a["dynamic_roi"],
            "act_clahe": sub_a["clahe"],
            "act_upscale": sub_a["upscale"],
            "act_soft_fallback": sub_a["soft_fallback"],
            "pnp_ms": round(pnp_ms, 3),
            "pure_pnp_ms": round(pure_pnp_ms, 3),
            "flow_ms": round(flow_ms, 3),
            "queue_wait_ms": round(queue_wait_ms, 3),
            "processing_wall_ms": round(processing_wall_ms, 3),
            "result_age_ms": round(result_age_ms, 3),
            "instantaneous_fps": round(inst_fps, 2),
            "queue_depth": queue_depth,
            "dropped_frames_before": dropped_before,
            "reference_frame_id": self.ref_fid if self.ref_fid is not None else "",
            "calibration_status": self.calibration_status,
            "geometry_version": self.geometry_version,
            "angle_convention": "R=Rz(yaw)*Ry(pitch)*Rx(roll)",
            "camera_to_robot_calibrated": False,
            "filter_label": FILTER_LABEL if self.pose_filter is not None else "FILTER_DISABLED",
            "layout_version": self.layout_version,
            "pose_estimator": depth_info["pose_estimator"],
            "depth_prior_shift_mm": depth_info["depth_prior_shift_mm"],
            "sigma_z_post_mm": depth_info["sigma_z_post_mm"],
            "layout_state": self.layout_state,
            "detector_min_perimeter_px": self.min_marker_perimeter_px if self.min_marker_perimeter_px is not None else "LEGACY_RELATIVE_RATE",
        }
        return row, T_ck, used_det
