"""V39 — NÉT LIỀN MẠCH THEO ĐƯỜNG ĐI NGÒI BÚT MẪU (E:/datn/New_data).

Mỗi chữ có một ảnh mẫu đường đi của ngòi bút: chấm xanh = đặt bút, chấm đỏ = nhấc bút, 1→2 nét thứ nhất, 3→4 nét
thứ hai. Đường mẫu đã được trích một lần thành `data/net_but_mau.json` (thứ tự, chiều, số nét). Ở đây:

1. Đăng ký hình học: biến đổi affine (không lật) đưa đường mẫu (pixel ảnh mẫu, chiều đọc) lên khung xương mực thật
   của chữ (mm, hệ giấy), tối thiểu khoảng cách chamfer hai chiều.
2. Map-matching (Viterbi) từng nét mẫu lên đồ thị khung xương: trạng thái = (cạnh, chiều đi); chuyển cạnh chỉ qua
   nút chung (kể cả quay đầu ở đầu cụt - đỉnh nhọn); đi lùi trên cùng một cạnh bị phạt.
   → mỗi nét robot là MỘT lượt liền mạch, đúng thứ tự, đúng chiều và đúng số nét của mẫu; hình dạng lấy từ mực thật.
   Chỗ mẫu đi lên rồi quay xuống trên cùng một nét (thân d, vòng h, móc b) được giữ nguyên (đi lại có chủ đích).
3. Nhánh khung xương mẫu không đi qua: nhánh cụt chạm vào nét → đi vào rồi quay ra ngay khi bút đi qua chỗ đó
   (vẫn liền mạch); phần còn lại mới thành nét riêng (ghi rõ trong báo cáo).
4. Hoàn thiện như V38 (`skeleton_path.finish_polylines`): làm trơn, căn giữa mặt cắt, tối ưu bề rộng (biên dạng trơn,
   nút 3 mm), kéo dài đầu/cuối một chiều vào đốm.

Trạng thái: PROVISIONAL. Mẫu là đường đi của cùng kiểu chữ, không phải của đúng mẫu video → hình dạng luôn lấy từ
mực thật, mẫu chỉ quyết định thứ tự / chiều / số nét / chỗ nối.
"""
from __future__ import annotations

import hashlib
import json
import math
import re
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
from scipy.spatial import cKDTree

from .skeleton_path import (
    _Graph, _Trail, _assign_edges, build_skeleton, center_in_section,
    extend_ends, finish_polylines, optimize_widths_knots, plan_trails,
    smooth_trail, trail_polyline,
)

REF_VERSION = "V40C3_20261210"
_LOCAL_REF_FILE = Path(__file__).resolve().parents[1] / "data" / "net_but_mau.json"
_ORIG_REF_FILE = (
    Path(__file__).resolve().parents[3]
    / "xu_ly_anh"
    / "GOI_THU_PHAP_V42_4_20261213"
    / "HE_THONG"
    / "CHUONG_TRINH"
    / "data"
    / "net_but_mau.json"
)
REF_FILE = _LOCAL_REF_FILE if _LOCAL_REF_FILE.is_file() else _ORIG_REF_FILE
_REF_CACHE: Dict[str, Any] = {}


def _ref_file_sha256() -> str:
    if "sha256" not in _REF_CACHE:
        try:
            _REF_CACHE["sha256"] = hashlib.sha256(REF_FILE.read_bytes()).hexdigest()[:16]
        except Exception:
            _REF_CACHE["sha256"] = "missing"
    return _REF_CACHE["sha256"]


def _ref_cache_path(D: Dict[str, Any]) -> Optional[Path]:
    rd = D.get("run_dir")
    if not rd:
        return None
    p = Path(rd)
    # Tuyệt đối không ghi cache vào E:\datn
    if "e:\\datn" in str(p).lower().replace("/", "\\"):
        return None
    d = p / "stroke_reconstruction"
    if not d.exists():
        return None
    return d / "ref_strokes_v39_cache.json"


def _make_cache_key(
    mode: str,
    key: Optional[str],
    ink_mask: np.ndarray,
    ppm: float,
    r_max_mm: Optional[float],
    finish_kw: Dict[str, Any],
    extra: Optional[Dict[str, Any]] = None,
) -> str:
    h = hashlib.sha256()
    ink_u8 = np.ascontiguousarray(np.asarray(ink_mask) > 0, dtype=np.uint8)
    h.update(f"{REF_VERSION}|{mode}|{key}|{_ref_file_sha256()}|{ink_u8.shape}|{ppm:.6f}|{r_max_mm}|".encode("utf-8"))
    h.update(json.dumps(sorted(finish_kw.items()), sort_keys=True, default=str).encode("utf-8"))
    if extra is not None:
        h.update(json.dumps(extra, sort_keys=True, default=str).encode("utf-8"))
    h.update(ink_u8.tobytes())
    return h.hexdigest()[:24]


def _load_disk_cache(D: Dict[str, Any], cache_key: str) -> Optional[Tuple[List[Dict[str, Any]], Dict[str, Any]]]:
    cp = _ref_cache_path(D)
    if cp is None or not cp.is_file():
        return None
    try:
        blob = json.loads(cp.read_text("utf-8"))
        entry = blob.get(cache_key)
        if not isinstance(entry, dict):
            return None
        out = []
        for o in entry.get("out") or []:
            oo = dict(o)
            oo["xy"] = np.asarray(oo["xy"], dtype=float)
            oo["r"] = np.asarray(oo["r"], dtype=float)
            if "r_inscribed" in oo and oo["r_inscribed"] is not None:
                oo["r_inscribed"] = np.asarray(oo["r_inscribed"], dtype=float)
            out.append(oo)
        rep = dict(entry.get("rep") or {})
        if isinstance(rep.get("v40c_pool"), list):
            pool_loaded = []
            for item in rep["v40c_pool"]:
                runs_l = []
                for o in item.get("runs") or []:
                    runs_l.append(dict(
                        xy=np.asarray(o["xy"], dtype=float),
                        r=np.asarray(o["r"], dtype=float),
                        reference_stroke=o.get("reference_stroke"),
                    ))
                pool_loaded.append(dict(mode=item["mode"], runs=runs_l))
            rep["v40c_pool"] = pool_loaded
        rep["cache_hit"] = True
        return out, rep
    except Exception:
        return None


def _save_disk_cache(D: Dict[str, Any], cache_key: str, out: List[Dict[str, Any]], rep: Dict[str, Any]) -> None:
    cp = _ref_cache_path(D)
    if cp is None:
        return
    # Chỉ cho phép ghi cache nếu nằm trong gói xu_ly_anh_v425, tuyệt đối không ghi đè gói gốc xu_ly_anh/
    try:
        local_root = Path(__file__).resolve().parents[1].resolve()
        if local_root not in cp.resolve().parents:
            return
    except Exception:
        return
    try:
        blob: Dict[str, Any] = {}
        if cp.is_file():
            try:
                old = json.loads(cp.read_text("utf-8"))
                if isinstance(old, dict):
                    blob = old
            except Exception:
                blob = {}
        ser_out = []
        for o in out:
            oo = dict(o)
            oo["xy"] = np.asarray(oo["xy"], dtype=float).tolist()
            oo["r"] = np.asarray(oo["r"], dtype=float).tolist()
            if "r_inscribed" in oo and oo["r_inscribed"] is not None:
                oo["r_inscribed"] = np.asarray(oo["r_inscribed"], dtype=float).tolist()
            ser_out.append(oo)
        ser_rep = dict(rep)
        ser_rep.pop("cache_hit", None)
        if isinstance(ser_rep.get("v40c_pool"), list):
            ser_pool = []
            for item in ser_rep["v40c_pool"]:
                ser_runs = []
                for o in item.get("runs") or []:
                    ser_runs.append(dict(
                        xy=np.asarray(o["xy"], dtype=float).round(3).tolist(),
                        r=np.asarray(o["r"], dtype=float).round(3).tolist(),
                        reference_stroke=o.get("reference_stroke"),
                    ))
                ser_pool.append(dict(mode=item["mode"], runs=ser_runs))
            ser_rep["v40c_pool"] = ser_pool
        # Giữ tối đa 8 khóa gần nhất để file cache gọn
        if len(blob) >= 8 and cache_key not in blob:
            blob = {}
        blob[cache_key] = dict(out=ser_out, rep=ser_rep)
        tmp = cp.with_suffix(".json.tmp")
        tmp.write_text(json.dumps(blob, ensure_ascii=False, default=str), encoding="utf-8")
        tmp.replace(cp)
    except Exception:
        pass


def load_reference() -> Dict[str, Any]:
    if "data" not in _REF_CACHE:
        try:
            _REF_CACHE["data"] = json.loads(REF_FILE.read_text("utf-8"))
        except Exception:
            _REF_CACHE["data"] = {}
    return _REF_CACHE["data"]


def letter_key(D: Dict[str, Any]) -> Optional[str]:
    """Ký tự của lần chạy từ đường dẫn outputs/<slug>/<mau>/<run>: 'A', 'U0102_A_..' -> 'Ă', 'DAU_HOI'."""
    rd = D.get("run_dir")
    if not rd:
        return None
    slug = Path(rd).parents[1].name
    m = re.match(r"^U([0-9A-Fa-f]{4})_", slug)
    if m:
        return chr(int(m.group(1), 16))
    return slug.upper() if slug.upper().startswith("DAU_") else slug


# ----------------------------------------------------------------------------- đăng ký hình học
def _to_reading(P_mm: np.ndarray, shape, ppm: float) -> np.ndarray:
    """Hệ giấy (mm) -> chiều đọc (mm): ảnh mực xoay 180° là chữ đúng chiều đọc."""
    H, W = shape
    return np.c_[(W - 1) / ppm - P_mm[:, 0], (H - 1) / ppm - P_mm[:, 1]]


def _project_affine(
    A: np.ndarray,
    max_ang_deg: float = 65.0,
    max_aniso: float = 0.65,
    min_scale: Optional[float] = None,
    max_scale: Optional[float] = None,
) -> np.ndarray:
    """Project 2x2 linear part A to orientation-preserving (det > 0), bounded rotation, scale & anisotropy."""
    U, sv, Vt = np.linalg.svd(A)
    if np.linalg.det(U @ Vt) < 0:
        U[:, -1] *= -1.0
    s0, s1 = max(float(sv[0]), 1e-6), max(float(sv[1]), 1e-6)
    if min_scale is not None:
        s0 = max(s0, min_scale)
        s1 = max(s1, min_scale)
    if max_scale is not None:
        s0 = min(s0, max_scale)
        s1 = min(s1, max_scale)
    gm = math.sqrt(s0 * s1)
    lim = math.exp(0.5 * max_aniso)
    s0 = min(max(s0, gm / lim), gm * lim)
    s1 = min(max(s1, gm / lim), gm * lim)
    R = U @ Vt
    ang = math.degrees(math.atan2(R[1, 0], R[0, 0]))
    if abs(ang) > max_ang_deg:
        r = math.radians(math.copysign(max_ang_deg, ang))
        R = np.array([[math.cos(r), -math.sin(r)], [math.sin(r), math.cos(r)]])
    return R @ (Vt.T @ np.diag([s0, s1]) @ Vt)


def _solve_weighted_affine(src: np.ndarray, dst: np.ndarray, w: np.ndarray) -> np.ndarray:
    """Weighted least-squares 2x3 affine M minimizing sum w_i || M [src_i, 1]^T - dst_i ||^2."""
    sw = np.sqrt(np.maximum(w, 1e-9))[:, None]
    X = np.c_[src, np.ones(len(src), float)] * sw
    Y = dst * sw
    coef, *_ = np.linalg.lstsq(X, Y, rcond=None)  # (3, 2)
    M = np.zeros((2, 3), float)
    M[0, :2], M[0, 2] = coef[:2, 0], coef[2, 0]
    M[1, :2], M[1, 2] = coef[:2, 1], coef[2, 1]
    return M


def _icp_affine(
    Qsub: np.ndarray,
    Ssub: np.ndarray,
    tS: cKDTree,
    M0: np.ndarray,
    cap: float,
    Q_ends: Optional[np.ndarray] = None,
    tEnds: Optional[cKDTree] = None,
    max_iter: int = 30,
    max_ang_deg: float = 65.0,
    min_scale: Optional[float] = None,
    max_scale: Optional[float] = None,
) -> np.ndarray:
    """P2: Fast bidirectional trimmed affine ICP with optional endpoint attraction."""
    M = M0.copy()
    cut = 2.5 * cap
    for _ in range(max_iter):
        T = Qsub @ M[:, :2].T + M[:, 2]
        d1, idx1 = tS.query(T)
        m1 = d1 <= cut
        if m1.sum() < max(6, int(0.4 * len(Qsub))):
            thr = float(np.percentile(d1, 80))
            m1 = d1 <= max(thr, 1e-6)
        src_list = [Qsub[m1]]
        dst_list = [Ssub[idx1[m1]] if len(Ssub) == len(tS.data) else tS.data[idx1[m1]]]
        w_list = [np.ones(int(m1.sum()), float) / max(int(m1.sum()), 1)]

        tT = cKDTree(T)
        d2, idx2 = tT.query(Ssub)
        m2 = d2 <= cut
        if m2.sum() < max(6, int(0.4 * len(Ssub))):
            thr2 = float(np.percentile(d2, 80))
            m2 = d2 <= max(thr2, 1e-6)
        src_list.append(Qsub[idx2[m2]])
        dst_list.append(Ssub[m2])
        w_list.append(np.ones(int(m2.sum()), float) / max(int(m2.sum()), 1))

        if Q_ends is not None and tEnds is not None and len(Q_ends):
            Te = Q_ends @ M[:, :2].T + M[:, 2]
            de, ie = tEnds.query(Te)
            me = de <= 3.0 * cap
            if me.any():
                src_list.append(Q_ends[me])
                dst_list.append(tEnds.data[ie[me]])
                w_list.append(np.full(int(me.sum()), 0.5 / max(len(Q_ends), 1), float))

        src = np.vstack(src_list)
        dst = np.vstack(dst_list)
        w = np.r_[tuple(w_list)]
        M_new = _solve_weighted_affine(src, dst, w)
        M_new[:, :2] = _project_affine(
            M_new[:, :2], max_ang_deg=max_ang_deg, max_aniso=0.65,
            min_scale=min_scale, max_scale=max_scale,
        )
        # Re-center translation after projection
        if len(src):
            ws = w / max(float(w.sum()), 1e-9)
            M_new[:, 2] = (ws[:, None] * (dst - src @ M_new[:, :2].T)).sum(0)
        delta = float(np.linalg.norm(M_new - M))
        M = M_new
        if delta < 1e-4:
            break
    return M


def _nonrigid_rbf_warp(
    T_strokes: List[np.ndarray],
    S: np.ndarray,
    skel_ends_reading: Optional[np.ndarray] = None,
    n_ctrl: int = 36,
    beta_frac: float = 0.22,
    max_disp_frac: float = 0.30,
    end_weight: float = 0.8,
) -> Tuple[List[np.ndarray], bool]:
    """P2 Stage-2: 2-stage coarse-to-fine smooth diffeomorphic Gaussian-RBF (CPD-style) refinement after global affine.
    Adapts generic template proportions smoothly to real calligraphy skeleton while strictly preserving
    orientation (det(I + J_v) > 0.20 everywhere) and bounding displacement <= max_disp_frac * diag."""
    if not T_strokes or len(S) < 4:
        return T_strokes, False
    T0_all = np.vstack(T_strokes)
    smin, smax = S.min(0), S.max(0)
    diag = max(float(np.linalg.norm(smax - smin)), 10.0)
    cap = max(0.10 * diag, 4.0)
    max_disp = max_disp_frac * diag
    tS = cKDTree(S)
    Ssub = S[:: max(1, len(S) // 500)]
    sub_idx = np.linspace(0, len(T0_all) - 1, min(len(T0_all), 450)).astype(int)
    ep_idx = []
    off = 0
    for st_ in T_strokes:
        if len(st_) >= 2:
            ep_idx.extend([off, off + len(st_) - 1])
        off += len(st_)
    tEnds = (cKDTree(skel_ends_reading)
             if skel_ends_reading is not None and len(skel_ends_reading) > 0 else None)

    def _chamfer(T_pts: np.ndarray) -> float:
        d1 = float(np.minimum(tS.query(T_pts)[0], cap).mean())
        d2 = float(np.minimum(cKDTree(T_pts).query(Ssub)[0], cap).mean())
        return d1 + d2

    cur_strokes = [st_.copy() for st_ in T_strokes]
    base_ch = _chamfer(T0_all[sub_idx])
    applied_any = False

    # Coarse-to-fine diffeomorphic stages: large bandwidth first, then local curve adaptation
    stages = (
        (beta_frac, (1.0, 0.30, 0.10), min(n_ctrl, 24), max_disp_frac),
        (0.45 * beta_frac, (0.25, 0.08, 0.025), n_ctrl, 0.75 * max_disp_frac),
        (0.28 * beta_frac, (0.12, 0.04), min(n_ctrl + 8, 44), 0.50 * max_disp_frac),
    )
    for b_frac, lams, nc, md_frac in stages:
        T_in_all = np.vstack(cur_strokes)
        T_in_sub = T_in_all[sub_idx]
        ctrl_idx = np.linspace(0, len(T_in_all) - 1, min(len(T_in_all), nc)).astype(int)
        C = T_in_all[ctrl_idx]
        beta = max(b_frac * diag, 12.0)
        md_stage = md_frac * diag
        T_in_ends = T_in_all[ep_idx] if ep_idx else None

        def rbf(X: np.ndarray, C_=C, b_=beta) -> np.ndarray:
            d2 = np.sum((X[:, None, :] - C_[None, :, :]) ** 2, axis=2)
            return np.exp(-d2 / (2.0 * b_ * b_))

        K_cc = rbf(C)
        K_sub = rbf(T_in_sub)
        K_ends = rbf(T_in_ends) if T_in_ends is not None else None
        diff_c = C[:, None, :] - C[None, :, :]
        gK = -(diff_c / (beta * beta)) * K_cc[:, :, None]

        def _check_diffeo(W_: np.ndarray, K_sub_=K_sub, gK_=gK, md_=md_stage, T_in_s_=T_in_sub) -> bool:
            disp = K_sub_ @ W_
            if float(np.linalg.norm(disp, axis=1).max()) > md_:
                return False
            # Also bound total displacement from original affine T0
            if float(np.linalg.norm((T_in_s_ + disp) - T0_all[sub_idx], axis=1).max()) > max_disp:
                return False
            J = np.einsum("imq,mp->ipq", gK_, W_)
            det = (1.0 + J[:, 0, 0]) * (1.0 + J[:, 1, 1]) - J[:, 0, 1] * J[:, 1, 0]
            return float(det.min()) > 0.20

        stage_ch0 = _chamfer(T_in_sub)
        W = np.zeros((len(C), 2), float)
        cur_sub = T_in_sub.copy()
        cut = 2.5 * cap
        for lam in lams:
            for _ in range(4):
                d1, idx1 = tS.query(cur_sub)
                m1 = d1 <= cut
                if m1.sum() < max(6, int(0.4 * len(cur_sub))):
                    m1 = d1 <= max(float(np.percentile(d1, 85)), 1e-6)
                K_rows = [K_sub[m1]]
                Y_rows = [tS.data[idx1[m1]] - T_in_sub[m1]]
                w_rows = [np.ones(int(m1.sum()), float) / max(int(m1.sum()), 1)]

                tT = cKDTree(cur_sub)
                d2, idx2 = tT.query(Ssub)
                m2 = d2 <= cut
                if m2.sum() < max(6, int(0.4 * len(Ssub))):
                    m2 = d2 <= max(float(np.percentile(d2, 85)), 1e-6)
                K_rows.append(K_sub[idx2[m2]])
                Y_rows.append(Ssub[m2] - T_in_sub[idx2[m2]])
                w_rows.append(np.ones(int(m2.sum()), float) / max(int(m2.sum()), 1))

                if T_in_ends is not None and tEnds is not None and K_ends is not None:
                    cur_ends = T_in_ends + K_ends @ W
                    de, ie = tEnds.query(cur_ends)
                    me = de <= 2.5 * cap
                    if me.any():
                        K_rows.append(K_ends[me])
                        Y_rows.append(tEnds.data[ie[me]] - T_in_ends[me])
                        w_rows.append(np.full(int(me.sum()), end_weight / max(len(T_in_ends), 1), float))

                Km = np.vstack(K_rows)
                Ym = np.vstack(Y_rows)
                wm = np.r_[tuple(w_rows)]
                A_sys = (Km.T * wm) @ Km + lam * K_cc + 1e-4 * np.eye(len(C))
                B_sys = (Km.T * wm) @ Ym
                try:
                    W_try = np.linalg.solve(A_sys, B_sys)
                except np.linalg.LinAlgError:
                    break
                ok_d = False
                for alpha in (1.0, 0.7, 0.45, 0.25):
                    W_cand = (1.0 - alpha) * W + alpha * W_try
                    if _check_diffeo(W_cand):
                        W = W_cand
                        cur_sub = T_in_sub + K_sub @ W
                        ok_d = True
                        break
                if not ok_d:
                    break
        if _chamfer(cur_sub) < stage_ch0 - 0.10 and _check_diffeo(W):
            cur_strokes = [st_ + rbf(st_) @ W for st_ in cur_strokes]
            applied_any = True

    if applied_any and _chamfer(np.vstack(cur_strokes)[sub_idx]) < base_ch - 0.10:
        return cur_strokes, True
    return T_strokes, False


def register(
    ref_strokes: List[np.ndarray],
    skel_mm_reading: np.ndarray,
    skel_ends_reading: Optional[np.ndarray] = None,
) -> Tuple[np.ndarray, Dict[str, Any]]:
    """P2: Affine 2x3 (ref px -> chiều đọc mm): ICP affine nhanh (5 góc x 2 tỉ lệ) + tinh chỉnh 1 lần Powell,
    kèm ràng buộc đầu-cuối nét (trọng số 0,5). Mục tiêu <= 5 s/chữ."""
    from scipy.optimize import minimize
    Q = np.vstack(ref_strokes)
    S = skel_mm_reading
    tS = cKDTree(S)
    qmin, qmax = Q.min(0), Q.max(0)
    smin, smax = S.min(0), S.max(0)
    qspan = np.maximum(qmax - qmin, 1e-6)
    sspan = np.maximum(smax - smin, 1e-6)
    sc = sspan / qspan
    diag_s = float(np.linalg.norm(sspan))
    cap = max(0.08 * diag_s, 3.0)
    Ssub = S[:: max(1, len(S) // 500)]
    Qsub = Q[:: max(1, len(Q) // 400)]

    # Điểm đầu và cuối của từng nét mẫu
    ep_pts = []
    for st_ in ref_strokes:
        if len(st_) >= 2:
            ep_pts.append(st_[0])
            ep_pts.append(st_[-1])
    Q_ends = np.asarray(ep_pts, float) if ep_pts else None
    tEnds = (cKDTree(skel_ends_reading)
             if skel_ends_reading is not None and len(skel_ends_reading) > 0 else None)

    def M_of(p):
        a, b, c, d, tx, ty = p
        return np.array([[a, b, tx], [c, d, ty]], float)

    def p_of(M):
        return np.array([M[0, 0], M[0, 1], M[1, 0], M[1, 1], M[0, 2], M[1, 2]], float)

    def cost(p):
        M = M_of(p)
        A = M[:, :2]
        det = float(np.linalg.det(A))
        if det <= 1e-12:
            return 1e6
        T = Qsub @ A.T + M[:, 2]
        d1 = np.minimum(tS.query(T)[0], cap).mean()
        d2 = np.minimum(cKDTree(T).query(Ssub)[0], cap).mean()
        ep_c = 0.0
        if Q_ends is not None and tEnds is not None:
            Te = Q_ends @ A.T + M[:, 2]
            ep_c = 0.5 * float(np.minimum(tEnds.query(Te)[0], cap).mean())
        _, sv, _ = np.linalg.svd(A)
        aniso = abs(math.log(max(float(sv[0]), 1e-9) / max(float(sv[1]), 1e-9)))
        ang = math.degrees(math.atan2(A[1, 0] - A[0, 1], A[0, 0] + A[1, 1]))
        return float(d1 + d2 + ep_c + 0.5 * max(0.0, aniso - 0.35) * cap + (0.0 if abs(ang) <= 65 else 1e3))

    cq = (qmin + qmax) / 2.0
    cs = (smin + smax) / 2.0
    rots = [0.0, -15.0, 15.0, -35.0, 35.0]
    # Nếu nét mẫu gần thẳng (dấu sắc/huyền), thêm góc PCA để căn chính xác góc nghiêng
    if min(qspan) / max(qspan) < 0.25:
        _, _, vtq = np.linalg.svd(Qsub - Qsub.mean(0), full_matrices=False)
        _, _, vts = np.linalg.svd(Ssub - Ssub.mean(0), full_matrices=False)
        aq = math.degrees(math.atan2(vtq[0, 1], vtq[0, 0]))
        as_ = math.degrees(math.atan2(vts[0, 1], vts[0, 0]))
        for cand_a in (as_ - aq, as_ - aq + 180.0, as_ - aq - 180.0):
            cand_a = ((cand_a + 180.0) % 360.0) - 180.0
            if abs(cand_a) <= 65.0:
                rots.append(cand_a)

    sc_iso_val = float(np.linalg.norm(sspan) / max(float(np.linalg.norm(qspan)), 1e-6))
    is_1d = (min(qspan) / max(qspan) < 0.25)
    sc_list = [np.full(2, sc_iso_val)]
    if not is_1d:
        sc_list.insert(0, sc)

    icp_cands = []
    if is_1d:
        # Nét thẳng 1D (dấu sắc/huyền): dùng trực tiếp khởi tạo đồng dạng theo PCA (tránh ma trận affine thiếu hạng)
        for rot in rots:
            r = math.radians(rot)
            R = np.array([[math.cos(r), -math.sin(r)], [math.sin(r), math.cos(r)]])
            A0 = R * sc_iso_val
            t0 = cs - A0 @ cq
            M0 = np.c_[A0, t0]
            p0 = p_of(M0)
            icp_cands.append((cost(p0), p0))
    else:
        for rot in rots:
            r = math.radians(rot)
            R = np.array([[math.cos(r), -math.sin(r)], [math.sin(r), math.cos(r)]])
            for scl in sc_list:
                A0 = R @ np.diag(scl)
                t0 = cs - A0 @ cq
                M0 = np.c_[A0, t0]
                Micp = _icp_affine(
                    Qsub, Ssub, tS, M0, cap, Q_ends=Q_ends, tEnds=tEnds, max_iter=30,
                    max_ang_deg=65.0,
                )
                picp = p_of(Micp)
                icp_cands.append((cost(picp), picp))

    icp_cands.sort(key=lambda x: x[0])
    # Chỉ dùng Powell tinh chỉnh từ nghiệm ICP tốt nhất (thử thêm nghiệm thứ 2 nếu khác biệt đáng kể)
    best_fun, best_x = icp_cands[0]
    refine_list = [icp_cands[0][1]]
    for c_val, px in icp_cands[1:4]:
        if float(np.linalg.norm(px - refine_list[0])) > 0.05 and c_val < best_fun * 1.35:
            refine_list.append(px)
            break
    for p0 in refine_list:
        res = minimize(cost, p0, method="Powell", options=dict(maxiter=600, xtol=1e-3, ftol=1e-4))
        if float(res.fun) < best_fun:
            best_fun, best_x = float(res.fun), res.x

    M = M_of(best_x)
    T = Q @ M[:, :2].T + M[:, 2]
    rep = dict(chamfer_mm=round(float(best_fun), 3),
               ref_to_ink_p95_mm=round(float(np.percentile(tS.query(T)[0], 95)), 2),
               scale=[round(float(v), 4) for v in np.linalg.svd(M[:, :2])[1]])
    return M, rep


def _register_stroke_local(
    Q_global_reading: np.ndarray,
    S_target_reading: np.ndarray,
    skel_ends_target: Optional[np.ndarray] = None,
    force_to_target: bool = False,
) -> Tuple[np.ndarray, float]:
    """P2.3: Đăng ký cục bộ bằng phép đồng dạng (dời + tỉ lệ + quay <= 30°) cho nét 2 lên phần khung xương chưa phủ."""
    from scipy.optimize import minimize
    if len(Q_global_reading) < 2 or len(S_target_reading) < 2:
        return Q_global_reading, float("inf")
    Q = Q_global_reading
    S = S_target_reading
    tS = cKDTree(S)
    Qsub = Q[:: max(1, len(Q) // 250)]
    Ssub = S[:: max(1, len(S) // 300)]
    cq = Q.mean(0)
    cs = S.mean(0)
    dq = max(float(np.linalg.norm(Q.max(0) - Q.min(0))), 1e-3)
    ds = max(float(np.linalg.norm(S.max(0) - S.min(0))), 1e-3)
    cap = max(0.15 * ds, 4.0)
    small_target = ds < 20.0
    s_lo, s_hi = (0.20, 2.50) if small_target else (0.60, 1.65)
    Q_ends = np.vstack([Q[0], Q[-1]])
    tEnds = (cKDTree(skel_ends_target)
             if skel_ends_target is not None and len(skel_ends_target) > 0 else None)

    def xform(pts, p):
        dx, dy, ls, th = p
        s = math.exp(ls)
        c, sn = math.cos(th), math.sin(th)
        R = np.array([[c, -sn], [sn, c]], float)
        return (pts - cq) @ (s * R).T + cq + np.array([dx, dy], float)

    def cost(p):
        dx, dy, ls, th = p
        s = math.exp(ls)
        if not (s_lo <= s <= s_hi) or abs(th) > math.radians(30.0):
            return 1e6
        T = xform(Qsub, p)
        d1 = float(np.minimum(tS.query(T)[0], cap).mean())
        d2 = float(np.minimum(cKDTree(T).query(Ssub)[0], cap).mean())
        ep_c = 0.0
        if tEnds is not None and not small_target:
            Te = xform(Q_ends, p)
            ep_c = 0.5 * float(np.minimum(tEnds.query(Te)[0], cap).mean())
        reg = 0.03 * cap * (abs(ls) + abs(th))
        return d1 + d2 + ep_c + reg

    p_id = np.array([0.0, 0.0, 0.0, 0.0], float)
    s_init = float(np.clip(ds / dq, s_lo, s_hi))
    p_cen = np.array([cs[0] - cq[0], cs[1] - cq[1], math.log(s_init), 0.0], float)
    inits = [p_id, p_cen]
    if not small_target:
        for deg in (-15.0, 15.0):
            inits.append(np.array([p_cen[0], p_cen[1], p_cen[2], math.radians(deg)], float))

    best_p = p_id
    best_c = cost(p_id)
    for p0 in inits:
        res = minimize(cost, p0, method="Powell", options=dict(maxiter=300, xtol=1e-3, ftol=1e-4))
        if float(res.fun) < best_c:
            best_c, best_p = float(res.fun), res.x

    Q_loc = xform(Q, best_p)
    p95_id = float(np.percentile(tS.query(Q)[0], 95))
    p95_loc = float(np.percentile(tS.query(Q_loc)[0], 95))
    if force_to_target or p95_loc < p95_id - 0.3 or best_c < cost(p_id) - 0.2:
        return Q_loc, p95_loc
    return Q, p95_id


# ----------------------------------------------------------------------------- map-matching lên đồ thị
class _EdgeIndex:
    def __init__(self, g: _Graph, ppm: float):
        self.g, self.ppm = g, ppm
        keys, P, S = [], [], []
        self.L = {}
        for k, e in g.edges.items():
            p = e["pts"] / ppm
            s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))] if len(p) > 1 else np.zeros(1)
            self.L[k] = float(s[-1])
            keys += [k] * len(p)
            P.append(p)
            S.append(s)
        self.keys = np.array(keys)
        self.P = np.vstack(P) if P else np.zeros((0, 2))
        self.S = np.r_[tuple(S)] if S else np.zeros(0)
        self.tree = cKDTree(self.P) if len(self.P) else None
        # khoảng cách đồ thị giữa các nút (Dijkstra, mm) và thành phần liên thông (P1)
        from scipy.sparse import coo_matrix
        from scipy.sparse.csgraph import connected_components, dijkstra
        self.nodes = list(g.nodes)
        self.nid = {n: i for i, n in enumerate(self.nodes)}
        r, c, w = [], [], []
        for k, e in g.edges.items():
            if e["u"] == e["v"]:
                continue
            i, j = self.nid[e["u"]], self.nid[e["v"]]
            r += [i, j]
            c += [j, i]
            w += [self.L[k], self.L[k]]
        n = len(self.nodes)
        G = coo_matrix((w, (r, c)), shape=(n, n)).tocsr() if n else None
        self.dist, self.pred = (dijkstra(G, directed=False, return_predecessors=True) if n else (None, None))
        if n:
            _, labels = connected_components(G, directed=False)
            self.node_comp = {self.nodes[i]: int(labels[i]) for i in range(n)}
        else:
            self.node_comp = {}
        self.edge_comp = {k: self.node_comp.get(e["u"], -1) for k, e in g.edges.items()}
        self.comp_edges: Dict[int, List[int]] = {}
        for k, cid in self.edge_comp.items():
            self.comp_edges.setdefault(cid, []).append(k)
        self._sub_cache: Dict[Tuple[int, ...], Tuple[np.ndarray, np.ndarray, np.ndarray, cKDTree]] = {}

    def _subset_index(self, allowed_edges: Optional[set] = None):
        if allowed_edges is None:
            return self.keys, self.P, self.S, self.tree
        key = tuple(sorted(allowed_edges))
        cached = self._sub_cache.get(key)
        if cached is not None:
            return cached
        m = np.isin(self.keys, list(key))
        kk, pp, ss = self.keys[m], self.P[m], self.S[m]
        tr = cKDTree(pp) if len(pp) else None
        res = (kk, pp, ss, tr)
        self._sub_cache[key] = res
        return res

    def node_path(self, a, b) -> List[Tuple[int, int]]:
        """Danh sách cạnh (k, chiều) đi ngắn nhất từ nút a tới nút b."""
        if a == b:
            return []
        if self.node_comp.get(a, -1) != self.node_comp.get(b, -2):
            return []
        ia, ib = self.nid[a], self.nid[b]
        if not np.isfinite(self.dist[ia, ib]):
            return []
        seq = [ib]
        while seq[-1] != ia:
            p = self.pred[ia, seq[-1]]
            if p < 0:
                return []
            seq.append(p)
        seq = seq[::-1]
        out = []
        for x, y in zip(seq[:-1], seq[1:]):
            nx_, ny_ = self.nodes[x], self.nodes[y]
            best = None
            for k, e in self.g.edges.items():
                if {e["u"], e["v"]} == {nx_, ny_} and (best is None or self.L[k] < self.L[best]):
                    best = k
            if best is None:
                return []
            out.append((best, 1 if self.g.edges[best]["u"] == nx_ else -1))
        return out


def _compute_ref_self_retrace(
    q: np.ndarray,
    ss: np.ndarray,
    dist_mm: float = 1.5,
    min_arc_mm: float = 5.0,
) -> Tuple[np.ndarray, float]:
    """P3: Xác định trên đường mẫu đã đăng ký phần mẫu tự đi lại:
    điểm mẫu nằm trong dist_mm (1,5 mm) của một điểm mẫu trước đó cách >= min_arc_mm (5 mm) theo chiều dài nét."""
    n = len(q)
    is_self = np.zeros(n, bool)
    if n < 2:
        return is_self, 0.0
    d2_thr = dist_mm * dist_mm
    for i in range(1, n):
        j_end = int(np.searchsorted(ss, ss[i] - min_arc_mm, side="right"))
        if j_end > 0:
            diff = q[:j_end] - q[i]
            if float(np.min(diff[:, 0] * diff[:, 0] + diff[:, 1] * diff[:, 1])) <= d2_thr:
                is_self[i] = True
    ds = np.r_[0.0, np.diff(ss)]
    return is_self, float(ds[is_self].sum())


def _compute_ref_self_retrace_width_aware(
    q: np.ndarray,
    ss: np.ndarray,
    dist_c: Optional[np.ndarray],
    ppm: float,
    ix: Optional[_EdgeIndex] = None,
    min_arc_mm: float = 5.0,
) -> Tuple[np.ndarray, float]:
    """P8.1: Đo phần mẫu tự đi lại có tính bề rộng mực cục bộ:
    2 đoạn mẫu cách nhau <= max(1,5 mm; 0,9 * bề rộng mực cục bộ) và ngược hướng (dot < -0,25),
    hoặc cách <= 1,5 mm như P3 -> tính là đi lại có chủ đích (vòng hẹp đầu A, móc C, chóp M/U bị mực lấp)."""
    n = len(q)
    is_self = np.zeros(n, bool)
    if n < 2:
        return is_self, 0.0
    tg = np.gradient(q, axis=0)
    tg /= np.maximum(np.linalg.norm(tg, axis=1, keepdims=True), 1e-9)
    # Bề rộng mực cục bộ (mm) tại từng điểm trên nét mẫu đã đăng ký
    w_loc = np.full(n, 4.0, float)
    if dist_c is not None:
        H_im, W_im = dist_c.shape
        uv = np.clip(np.round(q * ppm).astype(int), [0, 0], [W_im - 1, H_im - 1])
        w_d = 2.0 * dist_c[uv[:, 1], uv[:, 0]] / ppm
        w_loc = np.where(w_d > 0.5, w_d, w_loc)
    if ix is not None and ix.tree is not None:
        miss = w_loc <= 4.01
        if miss.any():
            _, jj = ix.tree.query(q[miss])
            # Lấy bán kính tại điểm khung xương gần nhất
            r_all = []
            for j_ in jj:
                k_ = int(ix.keys[j_])
                e_ = ix.g.edges[k_]
                r_all.append(2.0 * float(np.median(e_["r"])) / ppm)
            w_loc[miss] = np.maximum(w_loc[miss], np.asarray(r_all, float))
    for i in range(1, n):
        j_end = int(np.searchsorted(ss, ss[i] - min_arc_mm, side="right"))
        if j_end <= 0:
            continue
        diff = q[:j_end] - q[i]
        d2 = diff[:, 0] * diff[:, 0] + diff[:, 1] * diff[:, 1]
        if float(np.min(d2)) <= 1.5 * 1.5:
            is_self[i] = True
            continue
        # Ngược hướng trong dải 0,9 * bề rộng mực cục bộ
        dots = tg[:j_end] @ tg[i]
        opp = dots < -0.25
        if opp.any():
            thr = np.maximum(1.5, 0.9 * np.maximum(w_loc[:j_end], w_loc[i]))
            if bool((d2[opp] <= thr[opp] * thr[opp]).any()):
                is_self[i] = True
    ds = np.r_[0.0, np.diff(ss)]
    return is_self, float(ds[is_self].sum())


def _signed_area(pts: np.ndarray) -> float:
    """Diện tích có hướng của đường kín (dương = ngược chiều kim đồng hồ trong hệ toạ độ hiện hành)."""
    if len(pts) < 3:
        return 0.0
    x, y = pts[:, 0], pts[:, 1]
    return 0.5 * float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))


def _hungarian_match_strokes(
    rob_polys: List[np.ndarray],
    ref_polys: List[np.ndarray],
) -> List[int]:
    """P8.3: Ghép nét robot <-> nét mẫu bằng Hungarian theo khoảng cách Chamfer hai chiều.
    Trả về list ref_idx[i] tương ứng với rob_polys[i]."""
    from scipy.optimize import linear_sum_assignment
    nr, nq = len(rob_polys), len(ref_polys)
    if nr == 0 or nq == 0:
        return []
    C = np.zeros((nr, nq), float)
    for i, P in enumerate(rob_polys):
        tP = cKDTree(P)
        for j, Q in enumerate(ref_polys):
            tQ = cKDTree(Q)
            C[i, j] = float(tQ.query(P)[0].mean() + tP.query(Q)[0].mean())
    ri, ci = linear_sum_assignment(C)
    mapping = [-1] * nr
    for r_, c_ in zip(ri, ci):
        mapping[int(r_)] = int(c_)
    return mapping


def _stroke_topology_check(
    P_rob: np.ndarray,
    Q_ref: np.ndarray,
    is_closed_loop: bool = False,
) -> Tuple[float, bool]:
    """P8.2: Kiểm topo giữa nét robot và nét mẫu đã đăng ký:
    - Spearman rank correlation theo tham số mẫu (tôn trọng hướng tiếp tuyến tại chỗ tự đi lại).
    - Chiều đi trùng mẫu (độ tương đồng tiếp tuyến trung bình > 0,25 hoặc đúng chiều vòng kín)."""
    from scipy.stats import spearmanr
    if len(P_rob) < 4 or len(Q_ref) < 4:
        return 1.0, True
    if is_closed_loop:
        # Vòng kín: kiểm dấu diện tích có hướng + thứ tự góc/tham số theo vòng bắt đầu từ điểm gần P_rob[0]
        a_r = _signed_area(P_rob)
        a_q = _signed_area(Q_ref)
        dir_ok = (a_r * a_q) > 0 if (abs(a_r) > 1.0 and abs(a_q) > 1.0) else True
        dq = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(Q_ref, axis=0), axis=1))]
        L_q = max(float(dq[-1]), 1e-6)
        j0 = int(np.argmin(np.linalg.norm(Q_ref - P_rob[0], axis=1)))
        s0 = float(dq[j0])
        sub_r = P_rob[np.linspace(0, len(P_rob) - 1, min(len(P_rob), 80)).astype(int)]
        _, jj = cKDTree(Q_ref).query(sub_r)
        t_q = ((dq[jj] - s0) % L_q) / L_q
        # Bỏ 2 điểm đầu/cuối dễ nhảy wrap 0 <-> 1
        if len(t_q) >= 8:
            rho = float(spearmanr(np.arange(len(t_q) - 4), t_q[2:-2]).correlation)
            if not math.isfinite(rho):
                rho = 1.0
        else:
            rho = 1.0
        return round(rho, 4), bool(dir_ok)

    # Nét mở (có thể có tự đi lại như A, M, U, H, D): chiếu theo hướng tiếp tuyến để phân biệt lượt đi/lượt về
    dr = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(P_rob, axis=0), axis=1))]
    dq = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(Q_ref, axis=0), axis=1))]
    if dr[-1] < 20.0 or dq[-1] < 10.0:
        # Chấm ngắn (ví dụ chấm chữ I) không đủ chiều dài để tính tương quan hạng Spearman có nghĩa
        return 1.0, True
    # Lấy ~80 mẫu đều theo chiều dài cung
    sr = np.linspace(0.0, dr[-1], min(max(int(dr[-1] / 2.0), 12), 100))
    Pr = np.c_[np.interp(sr, dr, P_rob[:, 0]), np.interp(sr, dr, P_rob[:, 1])]
    sq = np.linspace(0.0, dq[-1], min(max(int(dq[-1] / 1.5), 24), 200))
    Qr = np.c_[np.interp(sq, dq, Q_ref[:, 0]), np.interp(sq, dq, Q_ref[:, 1])]
    tr = np.gradient(Pr, axis=0)
    tr /= np.maximum(np.linalg.norm(tr, axis=1, keepdims=True), 1e-9)
    tq = np.gradient(Qr, axis=0)
    tq /= np.maximum(np.linalg.norm(tq, axis=1, keepdims=True), 1e-9)
    # Ghép tôn trọng hướng tiếp tuyến + phá hoà nhẹ theo vị trí trước đó để không nhảy qua giao điểm/móc hẹp
    matched_sq = np.empty(len(Pr), float)
    cos_vals = np.empty(len(Pr), float)
    prev_sq = 0.0
    for i in range(len(Pr)):
        d2 = np.sum((Qr - Pr[i]) ** 2, axis=1)
        dots = tq @ tr[i]
        dmin = math.sqrt(float(d2.min()))
        same = (dots >= 0.0) & (d2 <= (dmin + 10.0) ** 2)
        if same.any():
            idxs = np.flatnonzero(same)
            # Ưu tiên điểm cùng hướng gần nhất; nếu 2 nhánh gần như trùng nhau (chỗ tự đi lại/móc), phá hoà bằng độ gần prev_sq
            sc_tie = d2[idxs] + (0.12 * np.abs(sq[idxs] - prev_sq)) ** 2
            j_best = int(idxs[int(np.argmin(sc_tie))])
        else:
            j_best = int(np.argmin(d2))
        matched_sq[i] = sq[j_best]
        prev_sq = sq[j_best]
        cos_vals[i] = float(dots[j_best])
    rho = float(spearmanr(sr, matched_sq).correlation)
    if not math.isfinite(rho):
        rho = 1.0
    dir_ok = float(np.mean(cos_vals)) > 0.25
    return round(rho, 4), bool(dir_ok)


def _split_at_cusps(
    P: np.ndarray,
    R: np.ndarray,
    angle_deg: float = 115.0,
    chord_mm: float = 2.0,
) -> List[Tuple[np.ndarray, np.ndarray]]:
    """P8.5: Tách polyline tại các điểm quay ngoặt / chóp nhọn (U-turn/cusp >= angle_deg) TRƯỚC khi làm trơn
    để smooth_trail và center_in_section không làm cùn chóp gai/nhánh cụt (chữ N, Ê, ...)."""
    P = np.asarray(P, float)
    R = np.asarray(R, float)
    n = len(P)
    if n < 7:
        return [(P, R)]
    s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    cos_thr = math.cos(math.radians(angle_deg))
    cusps: List[int] = []
    i = 2
    while i < n - 2:
        # Lấy vector dây cung trước/sau khoảng chord_mm để tránh nhiễu bậc thang pixel
        ib = int(np.searchsorted(s, max(0.0, s[i] - chord_mm), side="left"))
        if ib >= i:
            ib = i - 1
        ia = int(np.searchsorted(s, min(s[-1], s[i] + chord_mm), side="right")) - 1
        if ia <= i:
            ia = i + 1
        v1 = P[i] - P[ib]
        v2 = P[ia] - P[i]
        n1, n2 = float(np.linalg.norm(v1)), float(np.linalg.norm(v2))
        if n1 > 1e-4 and n2 > 1e-4:
            # Góc quay ngoặt >= angle_deg <=> cos(góc giữa v1 và v2) <= cos(angle_deg) (ví dụ 115° -> <= -0.42)
            # Cũng kiểm trực tiếp bước liền kề tại đỉnh nhọn 180°
            dot_c = float(np.dot(v1, v2) / (n1 * n2))
            u1 = P[i] - P[i - 1]
            u2 = P[i + 1] - P[i]
            nu1, nu2 = float(np.linalg.norm(u1)), float(np.linalg.norm(u2))
            dot_loc = float(np.dot(u1, u2) / (nu1 * nu2)) if (nu1 > 1e-6 and nu2 > 1e-6) else 1.0
            if dot_c <= cos_thr or dot_loc <= math.cos(math.radians(140.0)):
                # Chọn đỉnh sắc nhất trong cửa sổ +-2 mm
                best_j = i
                best_d = min(dot_c, dot_loc)
                j_hi = min(n - 2, int(np.searchsorted(s, s[i] + 2.0, side="right")))
                for j in range(i + 1, j_hi):
                    w1 = P[j] - P[j - 1]
                    w2 = P[j + 1] - P[j]
                    nw1, nw2 = float(np.linalg.norm(w1)), float(np.linalg.norm(w2))
                    if nw1 > 1e-6 and nw2 > 1e-6:
                        dl = float(np.dot(w1, w2) / (nw1 * nw2))
                        if dl < best_d:
                            best_d, best_j = dl, j
                if not cusps or (s[best_j] - s[cusps[-1]] >= 2.0):
                    cusps.append(best_j)
                i = max(j_hi, best_j + 2)
                continue
        i += 1
    if not cusps:
        return [(P, R)]
    cuts = [0] + cusps + [n - 1]
    pieces = []
    for a, b in zip(cuts[:-1], cuts[1:]):
        if b - a >= 1:
            pieces.append((P[a:b + 1], R[a:b + 1]))
    return pieces if pieces else [(P, R)]


def _finish_polylines_v39(
    polys: List[Dict[str, Any]],
    ink_mask: np.ndarray,
    dist_c: np.ndarray,
    ppm: float,
    rep: Dict[str, Any],
    optimize: bool = True,
    ratio: float = 1.0,
    r_max_mm: Optional[float] = None,
    extend: bool = True,
    smooth_mm: float = 1.2,
    knot_mm: float = 3.0,
    center: bool = True,
    reg_ref_paper: Optional[List[np.ndarray]] = None,
    closed_loop_indices: Optional[set] = None,
) -> List[Dict[str, Any]]:
    """P8.5 + P8.3: Hoàn thiện nét V39 — tách tại U-turn/cusp trước smooth_trail & center_in_section để giữ chóp
    (chỉ cho nét dài >= 25 mm và chỉ giữ bản tách cusp nếu IoU không thấp hơn bản mượt chuẩn);
    giới hạn extend_ends đầu nét <= 0,6*w và <= 60° (vẫn giữ mở rộng ngắn <= 3,5 mm vào đốm đầu nét)."""
    import cv2
    ink_b = np.asarray(ink_mask) > 0
    H_, W_ = dist_c.shape

    def _run_variant(use_cusp_split: bool) -> Tuple[List[Dict[str, Any]], Dict[str, Any], float]:
        rep_v: Dict[str, Any] = {}
        out_v = []
        for o in polys:
            P0, R0 = np.asarray(o["xy"], float), np.asarray(o["r"], float)
            if len(P0) < 2:
                continue
            L_p0 = float(np.linalg.norm(np.diff(P0, axis=0), axis=1).sum())
            sub_pieces = _split_at_cusps(P0, R0, angle_deg=115.0) if (use_cusp_split and L_p0 >= 25.0) else [(P0, R0)]
            P_parts, R_parts = [], []
            for idx_p, (Ps, Rs) in enumerate(sub_pieces):
                if len(Ps) >= 2:
                    Ps_s, Rs_s = smooth_trail(Ps, Rs, dist_c, ppm, sigma_mm=smooth_mm)
                    if center and len(Ps_s) >= 5:
                        Ps_c, _ = center_in_section(Ps_s, ink_b, ppm, r_ref=Rs_s)
                        if len(sub_pieces) > 1:
                            Ps_c[0], Ps_c[-1] = Ps_s[0], Ps_s[-1]
                        uv_ = np.clip(np.round(Ps_c * ppm).astype(int), [0, 0], [W_ - 1, H_ - 1])
                        rn = dist_c[uv_[:, 1], uv_[:, 0]] / ppm
                        Rs_s = np.where(rn > 0, rn, Rs_s)
                        Ps_s = Ps_c
                    if idx_p > 0 and len(P_parts):
                        Ps_s, Rs_s = Ps_s[1:], Rs_s[1:]
                    if len(Ps_s):
                        P_parts.append(Ps_s)
                        R_parts.append(Rs_s)
            if not P_parts:
                continue
            P = np.vstack(P_parts)
            R = np.r_[tuple(R_parts)]
            out_v.append(dict(o, xy=P, r=R, r_inscribed=R.copy()))
        if optimize and out_v:
            Rn, rep3 = optimize_widths_knots([o["xy"] for o in out_v], [o["r"] for o in out_v], ink_mask, ppm, ratio=ratio,
                                             r_max_mm=r_max_mm, knot_mm=knot_mm)
            for o, r in zip(out_v, Rn):
                o["r"] = r
            rep_v.update(width_opt=rep3)
        if extend and out_v:
            pre_starts = [(o["xy"][0].copy(), o["xy"][-1].copy(), float(o["r"][0]), o["xy"][min(3, len(o["xy"]) - 1)] - o["xy"][0]) for o in out_v]
            Pn, Rn, rep4 = extend_ends([o["xy"] for o in out_v], [o["r"] for o in out_v], ink_mask, ppm, ratio=ratio,
                                       r_max_mm=r_max_mm)
            cl_set = closed_loop_indices or set()
            for o_idx, (o, p_, r_, (p0_pre, p1_pre, r0_pre, t0_vec)) in enumerate(zip(out_v, Pn, Rn, pre_starts)):
                # Vòng kín (O, vòng Ơ/Ô): không extend hai đầu vì đã khép kín mượt
                ref_i = (int(o["reference_stroke"]) - 1) if o.get("reference_stroke") is not None else o_idx
                if ref_i in cl_set:
                    continue
                L_o = float(np.linalg.norm(np.diff(o["xy"], axis=0), axis=1).sum()) if len(o["xy"]) >= 2 else 0.0
                q_ref_i = (np.asarray(reg_ref_paper[ref_i], float)
                           if (reg_ref_paper is not None and 0 <= ref_i < len(reg_ref_paper)) else None)
                if len(p_) >= 3:
                    d_pre0 = np.linalg.norm(p_ - p0_pre[None, :], axis=1)
                    idx0 = int(np.argmin(d_pre0))
                    if idx0 > 0 and float(d_pre0[idx0]) < 1e-3:
                        w_start = max(2.0 * r0_pre, 6.0)
                        max_ext = max(0.6 * w_start, 4.0)
                        nt0 = float(np.linalg.norm(t0_vec))
                        back_dir = (-t0_vec / nt0) if nt0 > 1e-6 else None
                        d0_ref_pre = float(np.linalg.norm(p0_pre - q_ref_i[0])) if q_ref_i is not None else 0.0
                        se_cap0 = max(4.6, d0_ref_pre + 0.1)
                        keep_from = idx0
                        cum_ext = 0.0
                        for j in range(idx0 - 1, -1, -1):
                            sl = float(np.linalg.norm(p_[j] - p_[j + 1]))
                            cum_ext += sl
                            if L_o >= 25.0 and cum_ext > max_ext + 1e-6:
                                break
                            if q_ref_i is not None and float(np.linalg.norm(p_[j] - q_ref_i[0])) > se_cap0:
                                break
                            if L_o >= 25.0 and back_dir is not None and cum_ext > 3.5:
                                chord_v = p_[j] - p0_pre
                                cl = float(np.linalg.norm(chord_v))
                                if cl > 1e-6 and float(np.dot(chord_v / cl, back_dir)) < math.cos(math.radians(60.0)):
                                    break
                            keep_from = j
                        if keep_from > 0:
                            p_ = p_[keep_from:]
                            r_ = r_[keep_from:]
                    # V40-B: Chặn cả mở rộng ĐUÔI nét để không đẩy điểm nhấc bút vượt quá 4,6 mm so với Q_ref[-1]
                    if q_ref_i is not None and len(p_) >= 3:
                        d_pre1 = np.linalg.norm(p_ - p1_pre[None, :], axis=1)
                        idx1 = int(np.argmin(d_pre1))
                        if idx1 < len(p_) - 1 and float(d_pre1[idx1]) < 1e-3:
                            d1_ref_pre = float(np.linalg.norm(p1_pre - q_ref_i[-1]))
                            se_cap1 = max(4.6, d1_ref_pre + 0.1)
                            keep_to = idx1
                            for j in range(idx1 + 1, len(p_)):
                                if float(np.linalg.norm(p_[j] - q_ref_i[-1])) > se_cap1:
                                    break
                                keep_to = j
                            if keep_to < len(p_) - 1:
                                p_ = p_[:keep_to + 1]
                                r_ = r_[:keep_to + 1]
                o["xy"], o["r"] = p_, r_
            rep_v.update(end_extend=rep4)
        sm = np.zeros((H_, W_), np.uint8)
        for o in out_v:
            for (xm_, ym_), rm_ in zip(o["xy"], o["r"]):
                cv2.circle(sm, (int(round(xm_ * ppm)), int(round(ym_ * ppm))), max(int(round(rm_ * ppm)), 1), 1, -1)
        sb = sm > 0
        iou_v = float((sb & ink_b).sum()) / max(int((sb | ink_b).sum()), 1)
        return out_v, rep_v, iou_v

    has_any_cusp = any(
        len(o["xy"]) >= 7
        and float(np.linalg.norm(np.diff(np.asarray(o["xy"], float), axis=0), axis=1).sum()) >= 25.0
        and len(_split_at_cusps(np.asarray(o["xy"], float), np.asarray(o["r"], float), angle_deg=115.0)) > 1
        for o in polys
    )
    out_std, rep_std, iou_std = _run_variant(False)
    if has_any_cusp:
        out_csp, rep_csp, iou_csp = _run_variant(True)
        if iou_csp >= iou_std - 0.0025:
            rep.update(rep_csp)
            return out_csp
    rep.update(rep_std)
    return out_std


def _viterbi_in_component(
    ix: _EdgeIndex,
    q: np.ndarray,
    allowed_edges: set,
    step_mm: float = 1.0,
    radius_mm: float = 14.0,
    sigma_mm: float = 2.0,
    back_pen: float = 2.0,
    switch_pen: float = 0.6,
    is_self_retrace: Optional[np.ndarray] = None,
    prev_used_edges: Optional[set] = None,
    retrace_pen_per_mm: float = 2.0,
) -> Tuple[float, List[Tuple[int, int, float, float]]]:
    """Viterbi (P1+P3) restricted strictly to edges inside ONE connected component.
    Tracks previously exited edges (bitmask) so revisiting an already-traversed edge outside
    ref_self_retrace incurs +2.0/mm penalty, while uncovered parallel edges are preferred."""
    g = ix.g
    keys_s, P_s, S_s, tree_s = ix._subset_index(allowed_edges)
    if tree_s is None or len(P_s) == 0:
        return np.inf, []
    states, emis = [], []
    for p in q:
        idx = tree_s.query_ball_point(p, radius_mm)
        if not idx:
            _, j = tree_s.query(p)
            idx = [int(j)]
        idx = np.asarray(idx, int)
        dist = np.linalg.norm(P_s[idx] - p, axis=1)
        st = []
        for k in np.unique(keys_s[idx]):
            m = keys_s[idx] == k
            jj = idx[m][int(np.argmin(dist[m]))]
            dk = float(np.min(dist[m]))
            for dr in (1, -1):
                st.append((int(k), dr, float(S_s[jj]), dk))
        st.sort(key=lambda x: x[3])
        st = st[:12]
        states.append(st)
        emis.append(np.array([x[3] / sigma_mm for x in st], float))

    def ends(k, dr):
        e = g.edges[k]
        return (e["u"], e["v"]) if dr > 0 else (e["v"], e["u"])

    ebit = {k: (1 << idx_) for idx_, k in enumerate(sorted(allowed_edges))}
    prev_stroke_mask = 0
    for k in (prev_used_edges or ()):
        prev_stroke_mask |= ebit.get(k, 0)

    n = len(q)
    self_ret = is_self_retrace if is_self_retrace is not None else np.zeros(n, bool)
    cost = emis[0].copy()
    # P3: per-state bitmask of edges already exited along the optimal prefix
    exited_mask = [0 for _ in states[0]]
    # Also remember step when each edge was last exited (to catch re-entry after >= 5 steps)
    back = []
    for i in range(1, n):
        prev, cur = states[i - 1], states[i]
        allow_ret = bool(self_ret[i])
        C = np.full((len(prev), len(cur)), np.inf)
        cand_mask = [[0] * len(cur) for _ in range(len(prev))]
        for a, (k1, d1, s1, _) in enumerate(prev):
            c1 = ix.edge_comp[k1]
            ent1, ext1 = ends(k1, d1)
            rem1 = (ix.L[k1] - s1) if d1 > 0 else s1
            e1 = g.edges[k1]
            is_loop1 = (e1["u"] == e1["v"])
            em_a = exited_mask[a]
            used_a = em_a | prev_stroke_mask
            for b, (k2, d2, s2, _) in enumerate(cur):
                if c1 != ix.edge_comp[k2]:
                    continue  # P1: never transition across disconnected components
                b2 = ebit.get(k2, 0)
                if k1 == k2 and d1 == d2:
                    prog = (s2 - s1) * d1
                    # Self-loop wrap fix (O, Ơ, Ô): crossing u==v forward is +step_mm, not -L!
                    if is_loop1 and prog < -0.5 * ix.L[k1]:
                        prog += ix.L[k1]
                    base_c = back_pen * max(0.0, -prog) + 0.2 * abs(prog - step_mm)
                    # P3: continuing on an already-exited edge (or previous stroke's edge)
                    if prev_stroke_mask & b2:
                        base_c += (0.5 if allow_ret else 3.5) * step_mm
                    elif em_a & b2:
                        base_c += (0.25 if allow_ret else retrace_pen_per_mm) * step_mm
                    C[a, b] = base_c
                    cand_mask[a][b] = em_a
                    continue
                ent2, ext2 = ends(k2, d2)
                part2 = s2 if d2 > 0 else (ix.L[k2] - s2)
                new_em = em_a | ebit.get(k1, 0)
                # Switching to same edge in reverse OR an already-exited / previously covered edge
                revisit_prev = bool(prev_stroke_mask & b2)
                revisit = (k2 == k1 and d1 == -d2) or bool(em_a & b2) or revisit_prev
                ret_c = 0.0
                if revisit:
                    pen_r = (0.8 if allow_ret else 3.5) if revisit_prev else (0.45 if allow_ret else retrace_pen_per_mm)
                    ret_c = pen_r * max(step_mm, min(part2, 6.0))
                if ext1 == ent2:
                    C[a, b] = switch_pen + 0.5 * max(0.0, rem1 + part2 - step_mm) + ret_c
                    cand_mask[a][b] = new_em
                else:
                    dn = ix.dist[ix.nid[ext1], ix.nid[ent2]]
                    if np.isfinite(dn):
                        npth = ix.node_path(ext1, ent2)
                        inter_ret = 0.0
                        for kk, _ in npth:
                            bk = ebit.get(kk, 0)
                            if (used_a & bk) and not allow_ret:
                                inter_ret += retrace_pen_per_mm * ix.L[kk]
                            new_em |= bk
                        C[a, b] = 3.0 * switch_pen + 1.0 * max(0.0, rem1 + dn + part2 - step_mm) + ret_c + inter_ret
                        cand_mask[a][b] = new_em
        tot = cost[:, None] + C
        bi = np.argmin(tot, axis=0)
        new_cost = tot[bi, np.arange(len(cur))] + emis[i]
        if not np.any(np.isfinite(new_cost)):
            return np.inf, []
        cost = new_cost
        exited_mask = [cand_mask[int(bi[b])][b] for b in range(len(cur))]
        back.append(bi)
    j = int(np.argmin(cost))
    best_cost = float(cost[j])
    if not np.isfinite(best_cost):
        return np.inf, []
    path = [j]
    for bi in back[::-1]:
        j = int(bi[j])
        path.append(j)
    path = path[::-1]
    seq = [states[i][path[i]] for i in range(n)]
    return best_cost, seq


def match_stroke(
    ix: _EdgeIndex,
    Q: np.ndarray,
    step_mm: float = 1.0,
    radius_mm: float = 14.0,
    sigma_mm: float = 2.0,
    back_pen: float = 2.0,
    switch_pen: float = 0.6,
    allowed_edges: Optional[set] = None,
    warnings_out: Optional[List[str]] = None,
    prev_used_edges: Optional[set] = None,
    retrace_meta_out: Optional[Dict[str, float]] = None,
    dist_c: Optional[np.ndarray] = None,
    ppm: float = 4.0,
) -> List[List[Tuple[int, int, float, float]]]:
    """Viterbi (P1+P3+P8.1): nét mẫu (mm, hệ giấy) -> danh sách các mảnh LIỀN MẠCH [(cạnh, chiều, s_đầu, s_cuối)].
    Không bao giờ nối thẳng giữa 2 thành phần rời nhau; đi lại ngoài phần mẫu tự đi lại bị phạt +2,0/mm."""
    g = ix.g
    d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(Q, axis=0), axis=1))]
    ss = np.arange(0, d[-1] + 1e-9, step_mm) if d[-1] > step_mm else np.array([0.0, d[-1]])
    q = np.c_[np.interp(ss, d, Q[:, 0]), np.interp(ss, d, Q[:, 1])]
    is_self_strict, ref_self_mm = _compute_ref_self_retrace(q, ss, dist_mm=1.5, min_arc_mm=5.0)
    is_self_tol, ref_self_tol_mm = _compute_ref_self_retrace_width_aware(
        q, ss, dist_c=dist_c, ppm=ppm, ix=ix, min_arc_mm=5.0,
    )
    is_self = is_self_strict | is_self_tol
    if retrace_meta_out is not None:
        retrace_meta_out["ref_self_retrace_mm"] = float(retrace_meta_out.get("ref_self_retrace_mm", 0.0)) + ref_self_mm
        retrace_meta_out["ref_self_retrace_tol_mm"] = float(retrace_meta_out.get("ref_self_retrace_tol_mm", 0.0)) + max(ref_self_mm, ref_self_tol_mm)

    def ends(k, dr):
        e = g.edges[k]
        return (e["u"], e["v"]) if dr > 0 else (e["v"], e["u"])

    # Candidate connected components intersected with allowed_edges
    if allowed_edges is not None:
        comp_cands: Dict[int, set] = {}
        for k in allowed_edges:
            if k in ix.edge_comp:
                comp_cands.setdefault(ix.edge_comp[k], set()).add(k)
    else:
        comp_cands = {cid: set(elist) for cid, elist in ix.comp_edges.items()}

    best_cost = np.inf
    best_seq: List[Tuple[int, int, float, float]] = []
    for cid, cedges in comp_cands.items():
        if not cedges:
            continue
        c_val, seq_c = _viterbi_in_component(
            ix, q, cedges, step_mm=step_mm, radius_mm=radius_mm,
            sigma_mm=sigma_mm, back_pen=back_pen, switch_pen=switch_pen,
            is_self_retrace=is_self, prev_used_edges=prev_used_edges,
        )
        if c_val < best_cost and seq_c:
            best_cost, best_seq = c_val, seq_c

    if not best_seq:
        if warnings_out is not None:
            warnings_out.append("MATCH_STROKE_EMPTY")
        return []

    # Gộp thành các mảnh liền mạch trên đồ thị; P1: không bao giờ nối thẳng khi node_path rỗng
    pieces: List[List[List[Any]]] = []
    segs: List[List[Any]] = []
    for k, dr, s, _ in best_seq:
        if segs and segs[-1][0] == k and segs[-1][1] == dr:
            e_k = g.edges[k]
            is_loop_k = (e_k["u"] == e_k["v"])
            delta_s = (s - segs[-1][3]) * dr
            if is_loop_k and delta_s < -0.5 * ix.L[k]:
                # Self-loop wrap forward through node u==v: close current half and start second half seamlessly
                segs[-1][3] = ix.L[k] if dr > 0 else 0.0
                segs.append([k, dr, 0.0 if dr > 0 else ix.L[k], s])
            elif delta_s > 0:
                segs[-1][3] = s
            continue
        if segs:
            k0, d0 = segs[-1][0], segs[-1][1]
            ext0 = ends(k0, d0)[1]
            ent = ends(k, dr)[0]
            if ext0 == ent:
                segs[-1][3] = ix.L[k0] if d0 > 0 else 0.0
                segs.append([k, dr, 0.0 if dr > 0 else ix.L[k], s])
            else:
                npth = ix.node_path(ext0, ent)
                if npth:
                    segs[-1][3] = ix.L[k0] if d0 > 0 else 0.0
                    for kk, dd in npth:
                        segs.append([kk, dd, 0.0 if dd > 0 else ix.L[kk], ix.L[kk] if dd > 0 else 0.0])
                    segs.append([k, dr, 0.0 if dr > 0 else ix.L[k], s])
                else:
                    # P1: hai thành phần không nối nhau -> tách nét mới + cảnh báo, TUYỆT ĐỐI không nối dây cung
                    if warnings_out is not None:
                        warnings_out.append(f"DISCONNECTED_SPLIT({ext0}->{ent})")
                    pieces.append(segs)
                    segs = [[k, dr, s, s]]
        else:
            segs.append([k, dr, s, s])
    if segs:
        pieces.append(segs)
    return [[tuple(x) for x in pc] for pc in pieces if pc]


def _seg_points(ix: _EdgeIndex, k: int, dr: int, s0: float, s1: float) -> Tuple[np.ndarray, np.ndarray]:
    e = ix.g.edges[k]
    p = e["pts"] / ix.ppm
    r = e["r"] / ix.ppm
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))] if len(p) > 1 else np.zeros(1)
    lo, hi = min(s0, s1), max(s0, s1)
    m = (s >= lo - 1e-9) & (s <= hi + 1e-9)
    if m.sum() < 2:
        j = int(np.argmin(np.abs(s - s0)))
        m = np.zeros(len(s), bool)
        m[max(0, j - 1):j + 2] = True
    P, R = p[m], r[m]
    if dr < 0:
        P, R = P[::-1], R[::-1]
    return P, R


def _interval_overlap_len(intervals: List[Tuple[float, float]], lo: float, hi: float) -> float:
    """Overlap length of [lo, hi] with union of already-seen intervals on the same edge."""
    if hi <= lo + 1e-9 or not intervals:
        return 0.0
    clips = []
    for a, b in intervals:
        x0, x1 = max(lo, a), min(hi, b)
        if x1 > x0 + 1e-9:
            clips.append((x0, x1))
    if not clips:
        return 0.0
    clips.sort()
    tot = 0.0
    ca, cb = clips[0]
    for x0, x1 in clips[1:]:
        if x0 <= cb:
            cb = max(cb, x1)
        else:
            tot += cb - ca
            ca, cb = x0, x1
    tot += cb - ca
    return tot


def _interval_union_len(intervals: List[Tuple[float, float]]) -> float:
    """Total covered length of a list of [lo, hi] intervals on one edge (exact union, no double-count)."""
    if not intervals:
        return 0.0
    ivs = sorted((min(a, b), max(a, b)) for a, b in intervals if abs(b - a) > 1e-9)
    if not ivs:
        return 0.0
    tot = 0.0
    ca, cb = ivs[0]
    for a, b in ivs[1:]:
        if a <= cb:
            cb = max(cb, b)
        else:
            tot += cb - ca
            ca, cb = a, b
    return tot + (cb - ca)


def _edge_cov_map(walks, ix: _EdgeIndex) -> Dict[int, float]:
    ivs: Dict[int, List[Tuple[float, float]]] = {k: [] for k in ix.g.edges}
    for w in walks:
        for k, dr, s0, s1 in w:
            ivs.setdefault(k, []).append((min(s0, s1), max(s0, s1)))
    return {k: min(_interval_union_len(ivs.get(k, [])) / max(ix.L[k], 1e-6), 1.0) for k in ix.g.edges}


def _simplify_redundant_detours(walks, ix: _EdgeIndex) -> None:
    """P3: Bỏ các vòng đi-lại thừa (đi hết cạnh k rồi quay ngay lại cạnh k, hoặc vòng kín k lặp đôi)
    khi cạnh k vẫn được phủ đầy đủ ở nơi khác trong nét — giữ 100% tính liên tục đồ thị."""
    g = ix.g
    for _ in range(8):
        changed = False
        # Đếm số lần mỗi cạnh xuất hiện toàn phần trên tất cả các nét
        full_counts: Dict[int, int] = {}
        for w in walks:
            for k, dr, s0, s1 in w:
                if abs(s1 - s0) >= 0.85 * ix.L[k]:
                    full_counts[k] = full_counts.get(k, 0) + 1
        for w in walks:
            # 1) Bỏ cặp quay đầu thừa liên tiếp (k, +d, full), (k, -d, full) nếu k còn được đi chỗ khác
            i = 0
            while i + 1 < len(w):
                k1, d1, a1, b1 = w[i]
                k2, d2, a2, b2 = w[i + 1]
                e1 = g.edges[k1]
                is_full1 = abs(b1 - a1) >= 0.85 * ix.L[k1]
                is_full2 = abs(b2 - a2) >= 0.85 * ix.L[k2]
                if k1 == k2 and d1 == -d2 and is_full1 and is_full2 and full_counts.get(k1, 0) >= 3:
                    del w[i:i + 2]
                    full_counts[k1] -= 2
                    changed = True
                    continue
                # 2) Bỏ vòng kín tự khép (u==v) lặp nguyên vòng liên tiếp nếu đã đủ phủ
                if e1["u"] == e1["v"] and is_full1 and full_counts.get(k1, 0) >= 2:
                    # chỉ bỏ khi cả điểm vào trước đó và điểm ra sau đó đều ở đúng nút u==v
                    prev_ok = (i == 0) or ((g.edges[w[i - 1][0]]["v"] if w[i - 1][1] > 0 else g.edges[w[i - 1][0]]["u"]) == e1["u"])
                    next_ok = (i + 1 == len(w)) or ((g.edges[w[i + 1][0]]["u"] if w[i + 1][1] > 0 else g.edges[w[i + 1][0]]["v"]) == e1["u"])
                    if prev_ok and next_ok:
                        del w[i]
                        full_counts[k1] -= 1
                        changed = True
                        continue
                i += 1
        if not changed:
            break


def _densify_in_ink_cusps(
    xy: np.ndarray,
    r: np.ndarray,
    ink_bool: np.ndarray,
    dist_c: np.ndarray,
    ppm: float,
    max_cusp_mm: float = 3.5,
) -> Tuple[np.ndarray, np.ndarray]:
    """Densify small (1.2..3.5 mm) in-ink lateral steps caused by center_in_section flipping normals at 180° cusps.
    NEVER touches jumps > max_cusp_mm or segments leaving ink (true chord jumps remain exposed for P1 guard)."""
    H_im, W_im = ink_bool.shape
    if len(xy) < 2:
        return xy, r
    dxy = np.linalg.norm(np.diff(xy, axis=0), axis=1)
    if float(dxy.max()) <= 1.2:
        return xy, r
    out_p, out_r = [xy[0:1]], [r[0:1]]
    for i in range(len(xy) - 1):
        seg_l = float(dxy[i])
        if 1.2 < seg_l <= max_cusp_mm:
            n_s = max(int(math.ceil(seg_l / 0.5)), 2)
            t_s = np.linspace(0.0, 1.0, n_s + 1)[1:]
            pts = xy[i][None, :] + (xy[i + 1] - xy[i])[None, :] * t_s[:, None]
            uv = np.round(pts * ppm).astype(int)
            ok = (uv[:, 0] >= 0) & (uv[:, 0] < W_im) & (uv[:, 1] >= 0) & (uv[:, 1] < H_im)
            if ok.all() and bool(ink_bool[uv[:, 1], uv[:, 0]].all()):
                rs = r[i] + (r[i + 1] - r[i]) * t_s
                out_p.append(pts)
                out_r.append(rs)
                continue
        out_p.append(xy[i + 1:i + 2])
        out_r.append(r[i + 1:i + 2])
    return np.vstack(out_p), np.r_[tuple(out_r)]


def reference_runs(D: Dict[str, Any], ink_mask: np.ndarray, ppm: float = 4.0, r_max_mm: Optional[float] = None,
                   key: Optional[str] = None, use_cache: bool = True, **finish_kw) -> Tuple[List[Dict[str, Any]], Dict[str, Any]]:
    """Các nét robot theo đường mẫu: [{xy (mm), r (mm), span=None, run=chỉ số nét mẫu, edges}] + báo cáo.
    Trả về ([], rep) nếu chữ không có mẫu."""
    import cv2
    key = key or letter_key(D)
    ref = load_reference().get(key or "")
    rep: Dict[str, Any] = dict(version=REF_VERSION, letter=key)
    if not ref:
        rep["status"] = "NO_REFERENCE"
        return [], rep
    cache_key = _make_cache_key("REF", key, ink_mask, ppm, r_max_mm, finish_kw) if use_cache else None
    if cache_key is not None:
        cached = _load_disk_cache(D, cache_key)
        if cached is not None:
            return cached
    g, rep_g = build_skeleton(ink_mask, ppm, r_max_mm=r_max_mm)
    dist_c = rep_g.pop("dist")
    rep_g.pop("mask")
    rep.update(skeleton=rep_g)
    if not g.edges:
        rep["status"] = "NO_SKELETON"
        return [], rep
    S_paper = np.vstack([e["pts"] / ppm for e in g.edges.values()])
    shape = np.asarray(ink_mask).shape
    ink_bool = np.asarray(ink_mask) > 0
    H_im, W_im = ink_bool.shape
    ref_strokes = [np.asarray(s, float) for s in ref["strokes"]]
    # P2.2: đầu mút khung xương (nút bậc 1) dùng cho ràng buộc đầu-cuối khi đăng ký
    leaf_pts_paper = np.array([g.nodes[n]["xy"] / ppm for n in g.nodes if g.degree(n) == 1], float)
    skel_ends_reading = _to_reading(leaf_pts_paper, shape, ppm) if len(leaf_pts_paper) else None
    M, rep_r = register(ref_strokes, _to_reading(S_paper, shape, ppm), skel_ends_reading=skel_ends_reading)
    rep.update(registration=rep_r, ref_source=ref.get("source"), ref_strokes=len(ref_strokes))
    ix = _EdgeIndex(g, ppm)

    # P2.3: thành phần liên thông của mặt nạ mực -> gán nhãn thành phần mực cho mỗi cạnh khung xương
    _, ink_labels = cv2.connectedComponents(ink_bool.astype(np.uint8), connectivity=8)
    edge_ink_comp: Dict[int, int] = {}
    ink_comp_edges: Dict[int, List[int]] = {}
    for k, e in g.edges.items():
        uv = np.clip(np.round(e["pts"]).astype(int), [0, 0], [W_im - 1, H_im - 1])
        lbs = ink_labels[uv[:, 1], uv[:, 0]]
        nz = lbs[lbs > 0]
        ic = int(np.bincount(nz).argmax()) if len(nz) else 0
        edge_ink_comp[k] = ic
        ink_comp_edges.setdefault(ic, []).append(k)

    def _point_ink_comps(pts_paper: np.ndarray) -> np.ndarray:
        uv = np.round(pts_paper * ppm).astype(int)
        ok = (uv[:, 0] >= 0) & (uv[:, 0] < W_im) & (uv[:, 1] >= 0) & (uv[:, 1] < H_im)
        lbs = np.zeros(len(pts_paper), int)
        lbs[ok] = ink_labels[uv[ok, 1], uv[ok, 0]]
        miss = lbs == 0
        if miss.any() and ix.tree is not None:
            _, jj = ix.tree.query(pts_paper[miss])
            lbs[miss] = [edge_ink_comp.get(int(ix.keys[j]), 0) for j in jj]
        return lbs

    def _segment_inside_ink(a_mm: np.ndarray, b_mm: np.ndarray) -> bool:
        L_ab = float(np.linalg.norm(b_mm - a_mm))
        n_s = max(int(math.ceil(L_ab / 0.5)), 2)
        t_s = np.linspace(0.0, 1.0, n_s + 1)
        pts = a_mm[None, :] + (b_mm - a_mm)[None, :] * t_s[:, None]
        uv = np.round(pts * ppm).astype(int)
        ok = (uv[:, 0] >= 0) & (uv[:, 0] < W_im) & (uv[:, 1] >= 0) & (uv[:, 1] < H_im)
        if not ok.all():
            return False
        return bool(ink_bool[uv[:, 1], uv[:, 0]].all())

    tS_paper = cKDTree(S_paper)
    warnings_list: List[str] = []
    retrace_meta: Dict[str, float] = {"ref_self_retrace_mm": 0.0, "ref_self_retrace_tol_mm": 0.0}
    walks: List[List[Tuple[int, int, float, float]]] = []
    walk_ref_idx: List[int] = []
    reg_ref_paper: List[np.ndarray] = []
    per_stroke_p95: List[float] = []
    cov_running = {k: 0.0 for k in g.edges}

    # P2 Stage-2: Tinh chỉnh phi tuyến trơn bảo toàn định hướng (diffeomorphic RBF, det(I+J)>0.20) sau affine toàn cục
    S_all_read = _to_reading(S_paper, shape, ppm)
    init_strokes_read = [Qp @ M[:, :2].T + M[:, 2] for Qp in ref_strokes]
    warped_strokes_read, did_rbf = _nonrigid_rbf_warp(
        init_strokes_read, S_all_read, skel_ends_reading=skel_ends_reading,
        n_ctrl=28, beta_frac=0.25, max_disp_frac=0.25, end_weight=1.0,
    )
    rep_r["nonrigid_rbf_applied"] = bool(did_rbf)

    v40_fine_rbf = bool(finish_kw.pop("v40_fine_rbf", True))
    did_any_fine_rbf = False
    for si, Qp in enumerate(ref_strokes):
        Qr = warped_strokes_read[si]
        allowed: Optional[set] = None

        if len(ref_strokes) == 1:
            # P8.2: Chạy thêm ICP + RBF cục bộ cho chữ 1 nét nếu giảm p95 mà vẫn bảo toàn định hướng
            p95_before = float(np.percentile(cKDTree(S_all_read).query(Qr)[0], 95))
            Qr_loc, p95_loc = _register_stroke_local(Qr, S_all_read, skel_ends_target=skel_ends_reading, force_to_target=False)
            Qr_w, did_loc = _nonrigid_rbf_warp(
                [Qr_loc], S_all_read, skel_ends_reading=skel_ends_reading,
                n_ctrl=36, beta_frac=0.22, max_disp_frac=0.30, end_weight=1.6,
            )
            p95_after = float(np.percentile(cKDTree(S_all_read).query(Qr_w[0])[0], 95))
            if p95_after < p95_before - 0.15:
                Qr = Qr_w[0]
            elif p95_loc < p95_before - 0.15:
                Qr = Qr_loc
        elif si == 0 and len(ref_strokes) >= 2:
            # Khi chữ 2 nét có >= 2 thành phần mực/đồ thị riêng (I, Â, Ê, Ô, Ư, Ơ), tinh chỉnh cục bộ nét 1 trên thành phần của nó
            Qpaper_g0 = _to_reading(Qr, shape, ppm)
            lbs0 = _point_ink_comps(Qpaper_g0)
            nz0 = lbs0[lbs0 > 0]
            active_ics = [ic for ic, el in ink_comp_edges.items() if ic > 0 and el]
            if len(active_ics) >= 2 and len(nz0):
                vals0, cnts0 = np.unique(nz0, return_counts=True)
                ic0 = int(vals0[int(np.argmax(cnts0))])
                if float(cnts0.max()) / max(len(Qpaper_g0), 1) >= 0.80 and ink_comp_edges.get(ic0):
                    t_edges0 = list(ink_comp_edges[ic0])
                    allowed = set(t_edges0)
                    S_t0 = _to_reading(np.vstack([g.edges[k]["pts"] / ppm for k in t_edges0]), shape, ppm)
                    t_nd0 = {n for k in t_edges0 for n in (g.edges[k]["u"], g.edges[k]["v"]) if g.degree(n) == 1}
                    ends_t0 = (_to_reading(np.array([g.nodes[n]["xy"] / ppm for n in t_nd0], float), shape, ppm)
                               if t_nd0 else None)
                    Qr, _ = _register_stroke_local(Qr, S_t0, skel_ends_target=ends_t0, force_to_target=False)
                    Qr_w, _ = _nonrigid_rbf_warp([Qr], S_t0, skel_ends_reading=ends_t0, n_ctrl=28, beta_frac=0.22, max_disp_frac=0.28, end_weight=1.6)
                    Qr = Qr_w[0]
            elif len(ix.comp_edges) >= 2:
                # 2 thành phần đồ thị rời nhau trong cùng thành phần mực (ví dụ Ơ: vòng o và móc)
                _, jj0 = ix.tree.query(Qpaper_g0)
                cids0 = np.array([ix.edge_comp[int(ix.keys[j])] for j in jj0])
                vals0, cnts0 = np.unique(cids0, return_counts=True)
                cid0 = int(vals0[int(np.argmax(cnts0))])
                if float(cnts0.max()) / max(len(Qpaper_g0), 1) >= 0.80 and ix.comp_edges.get(cid0):
                    t_edges0 = list(ix.comp_edges[cid0])
                    allowed = set(t_edges0)
                    S_t0 = _to_reading(np.vstack([g.edges[k]["pts"] / ppm for k in t_edges0]), shape, ppm)
                    t_nd0 = {n for k in t_edges0 for n in (g.edges[k]["u"], g.edges[k]["v"]) if g.degree(n) == 1}
                    ends_t0 = (_to_reading(np.array([g.nodes[n]["xy"] / ppm for n in t_nd0], float), shape, ppm)
                               if t_nd0 else None)
                    Qr, _ = _register_stroke_local(Qr, S_t0, skel_ends_target=ends_t0, force_to_target=False)
                    Qr_w, _ = _nonrigid_rbf_warp([Qr], S_t0, skel_ends_reading=ends_t0, n_ctrl=28, beta_frac=0.22, max_disp_frac=0.28, end_weight=1.6)
                    Qr = Qr_w[0]

        if si >= 1:
            # P2.3 + P8.2/P8.3/P8.4: Đăng ký lại cục bộ cho nét 2 (chấm i, mũ â ê ô, trăng ă, móc ơ ư, gạch đ t)
            uncov_edges = [k for k in g.edges if cov_running[k] < 0.5]
            uncov_ics = [
                ic for ic, elist in ink_comp_edges.items()
                if ic > 0 and elist and all(cov_running[k] < 0.5 for k in elist)
            ]
            uncov_gcomps = [
                cid for cid, elist in ix.comp_edges.items()
                if elist and all(cov_running[k] < 0.5 for k in elist)
            ]
            target_edges: List[int] = []
            force_local = False
            if uncov_ics:
                Qpaper_g = _to_reading(Qr, shape, ppm)
                q_cen = Qpaper_g.mean(0)
                best_ic = min(
                    uncov_ics,
                    key=lambda ic: float(np.linalg.norm(
                        np.vstack([g.edges[k]["pts"] / ppm for k in ink_comp_edges[ic]]).mean(0) - q_cen
                    )),
                )
                target_edges = list(ink_comp_edges[best_ic])
                allowed = set(target_edges)
                force_local = True
            elif uncov_gcomps:
                Qpaper_g = _to_reading(Qr, shape, ppm)
                q_cen = Qpaper_g.mean(0)
                best_cid = min(
                    uncov_gcomps,
                    key=lambda cid: float(np.linalg.norm(
                        np.vstack([g.edges[k]["pts"] / ppm for k in ix.comp_edges[cid]]).mean(0) - q_cen
                    )),
                )
                target_edges = list(ix.comp_edges[best_cid])
                allowed = set(target_edges)
                force_local = True
            elif uncov_edges:
                target_edges = uncov_edges
            if target_edges:
                S_t_paper = np.vstack([g.edges[k]["pts"] / ppm for k in target_edges])
                S_t_read = _to_reading(S_t_paper, shape, ppm)
                t_nodes = {n for k in target_edges for n in (g.edges[k]["u"], g.edges[k]["v"]) if g.degree(n) == 1}
                ends_t_read = (_to_reading(np.array([g.nodes[n]["xy"] / ppm for n in t_nodes], float), shape, ppm)
                               if t_nodes else None)
                Qr, _ = _register_stroke_local(Qr, S_t_read, skel_ends_target=ends_t_read, force_to_target=force_local)
                if len(S_t_read) >= 12:
                    Qr_w, _ = _nonrigid_rbf_warp(
                        [Qr], S_t_read, skel_ends_reading=ends_t_read,
                        n_ctrl=30, beta_frac=0.22, max_disp_frac=0.35, end_weight=3.0,
                    )
                    Qr = Qr_w[0]

        # V40-B B2: Nếu p95 đăng ký vẫn > 3,8 mm (ví dụ M, D, U, Ă, Đ), tinh chỉnh thêm 1-2 nhịp RBF mịn
        # bảo toàn định hướng (diffeomorphism det > 0,20) để kéo đường mẫu sát khung xương thật trước khi chiếu.
        Qpaper = _to_reading(Qr, shape, ppm)                    # phép xoay 180° là tự nghịch đảo
        p95_s = float(np.percentile(tS_paper.query(Qpaper)[0], 95))
        if v40_fine_rbf and p95_s > 3.8:
            S_ref_tgt = (
                _to_reading(np.vstack([g.edges[k]["pts"] / ppm for k in allowed]), shape, ppm)
                if (allowed and len(allowed) >= 1) else S_all_read
            )
            ends_tgt = skel_ends_reading
            if allowed:
                t_nd_a = {n for k in allowed for n in (g.edges[k]["u"], g.edges[k]["v"]) if g.degree(n) == 1}
                ends_tgt = (_to_reading(np.array([g.nodes[n]["xy"] / ppm for n in t_nd_a], float), shape, ppm)
                            if t_nd_a else None)
            if len(S_ref_tgt) >= 12:
                for n_c, b_f, md_f, ew in ((44, 0.14, 0.28, 3.2), (56, 0.10, 0.22, 3.8)):
                    if p95_s <= 3.8:
                        break
                    Qr_f, did_f = _nonrigid_rbf_warp(
                        [Qr], S_ref_tgt, skel_ends_reading=ends_tgt,
                        n_ctrl=n_c, beta_frac=b_f, max_disp_frac=md_f, end_weight=ew,
                    )
                    if did_f:
                        Qp_f = _to_reading(Qr_f[0], shape, ppm)
                        p95_f = float(np.percentile(tS_paper.query(Qp_f)[0], 95))
                        if p95_f < p95_s - 0.10:
                            Qr, Qpaper, p95_s = Qr_f[0], Qp_f, p95_f
                            did_any_fine_rbf = True

        reg_ref_paper.append(Qpaper)
        per_stroke_p95.append(round(p95_s, 2))

        # P2.3 quy tắc chung: nếu >= 80% điểm nét mẫu sau đăng ký nằm trong 1 thành phần mực -> chỉ xét cạnh thành phần đó
        if allowed is None:
            lbs = _point_ink_comps(Qpaper)
            nz = lbs[lbs > 0]
            if len(nz):
                vals, cnts = np.unique(nz, return_counts=True)
                top_i = int(np.argmax(cnts))
                if float(cnts[top_i]) / max(len(Qpaper), 1) >= 0.80:
                    ic_dom = int(vals[top_i])
                    if ink_comp_edges.get(ic_dom):
                        allowed = set(ink_comp_edges[ic_dom])

        prev_used = {k for k, v in cov_running.items() if v >= 0.5} if si >= 1 else None
        pieces = match_stroke(
            ix, Qpaper, allowed_edges=allowed, warnings_out=warnings_list,
            prev_used_edges=prev_used, retrace_meta_out=retrace_meta,
            dist_c=dist_c, ppm=ppm,
        )
        for pc in pieces:
            walks.append(pc)
            walk_ref_idx.append(si + 1)
            for k, dr, s0, s1 in pc:
                cov_running[k] = max(cov_running[k], abs(s1 - s0) / max(ix.L[k], 1e-6))

    rep_r["per_stroke_p95_mm"] = per_stroke_p95
    if per_stroke_p95:
        rep_r["ref_to_ink_p95_mm"] = round(float(max(per_stroke_p95)), 2)
        all_q = np.vstack(reg_ref_paper)
        rep_r["overall_p95_mm"] = round(float(np.percentile(tS_paper.query(all_q)[0], 95)), 2)

    # Lưu chính xác đường mẫu đã đăng ký (hệ giấy mm) vào rep để audit_v40 đối chiếu thống nhất
    rep["reg_ref_paper"] = [np.asarray(q_, float).round(3).tolist() for q_ in reg_ref_paper]

    # V40-B V5: Tính ứng viên B (trực tiếp từ nét mẫu đã đăng ký) VÀ ứng viên A (đồ thị trục giữa nâng cấp),
    # rồi chọn ĐÚNG ứng viên đạt tiêu chí Mục 4 V40 tốt nhất (không luật riêng từng chữ).
    use_v40_dual = bool(finish_kw.pop("v40_direct", True)) and bool(reg_ref_paper)
    cand_b_out = None
    cand_b_rep = None
    dist_out_mm = cv2.distanceTransform((~ink_bool).astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE) / ppm
    ref_all_pts = np.vstack(reg_ref_paper) if reg_ref_paper else np.zeros((0, 2), float)
    t_ref_all_pts = cKDTree(ref_all_pts) if len(ref_all_pts) else None

    def _measure_v40_metrics(items: List[Dict[str, Any]], closed_idx_set: set) -> Dict[str, Any]:
        sm = np.zeros((H_im, W_im), np.uint8)
        ms_mm = 0.0
        mo_mm = 0.0
        for o_ in items:
            xy_ = np.asarray(o_["xy"], float)
            r_ = np.asarray(o_["r"], float).copy()
            if len(xy_) >= 2:
                ds_ = np.linalg.norm(np.diff(xy_, axis=0), axis=1)
                ms_mm = max(ms_mm, float(ds_.max()))
                # Phản ánh đúng trần độ dốc bề rộng của expressive_path (skeleton_width_slope=1.5 => dr/ds <= 0.75)
                # để việc chọn ứng viên A/B khớp sát IoU thật!
                for k_r_ in range(1, len(r_)):
                    r_[k_r_] = min(r_[k_r_], r_[k_r_ - 1] + 0.75 * float(ds_[k_r_ - 1]))
                for k_r_ in range(len(r_) - 2, -1, -1):
                    r_[k_r_] = min(r_[k_r_], r_[k_r_ + 1] + 0.75 * float(ds_[k_r_]))
            for (x_m, y_m), r_m in zip(xy_, r_):
                cv2.circle(sm, (int(round(x_m * ppm)), int(round(y_m * ppm))), max(int(round(r_m * ppm)), 1), 1, -1)
            uv_ = np.round(xy_ * ppm).astype(int)
            in_b_ = (uv_[:, 0] >= 0) & (uv_[:, 0] < W_im) & (uv_[:, 1] >= 0) & (uv_[:, 1] < H_im)
            if in_b_.any():
                mo_mm = max(mo_mm, float(dist_out_mm[uv_[in_b_, 1], uv_[in_b_, 0]].max()))
            if (~in_b_).any():
                mo_mm = 99.0
        sb_ = sm > 0
        iou_ = round(float((sb_ & ink_bool).sum() / max((sb_ | ink_bool).sum(), 1)), 4)
        rob_xy_ = [np.asarray(o_["xy"], float) for o_ in items if len(o_["xy"]) >= 2]
        if rob_xy_ and t_ref_all_pts is not None:
            rob_all_ = np.vstack(rob_xy_)
            p95_ = round(float(max(
                np.percentile(t_ref_all_pts.query(rob_all_)[0], 95),
                np.percentile(cKDTree(rob_all_).query(ref_all_pts)[0], 95),
            )), 2)
        else:
            p95_ = 99.0
        se_s, se_e, rhos_, dirs_ = [], [], [], []
        if len(rob_xy_) == len(reg_ref_paper) and len(rob_xy_) >= 1:
            mp_ = _hungarian_match_strokes(rob_xy_, reg_ref_paper)
            for ri_, qi_ in enumerate(mp_):
                if 0 <= qi_ < len(reg_ref_paper):
                    Pi_, Qi_ = rob_xy_[ri_], reg_ref_paper[qi_]
                    is_lp_ = qi_ in closed_idx_set
                    se_s.append(float(np.linalg.norm(Pi_[0] - Qi_[0])))
                    if is_lp_:
                        se_e.append(float(min(np.linalg.norm(Pi_[-1] - Pi_[0]), np.linalg.norm(Pi_[-1] - Qi_[-1]))))
                    else:
                        se_e.append(float(np.linalg.norm(Pi_[-1] - Qi_[-1])))
                    rh_, dr_ = _stroke_topology_check(Pi_, Qi_, is_closed_loop=is_lp_)
                    rhos_.append(round(float(rh_), 4))
                    dirs_.append(bool(dr_))
        se_max_ = round(max(se_s + se_e), 2) if (se_s and se_e) else None
        plen_ = round(sum(float(np.linalg.norm(np.diff(o_["xy"], axis=0), axis=1).sum()) for o_ in items if len(o_["xy"]) >= 2), 1)
        return dict(
            strokes=len(items),
            final_ink_iou=iou_,
            p95_rob_ref_mm=p95_,
            topology_spearman_per_stroke=rhos_,
            topology_spearman_min=round(min(rhos_), 4) if rhos_ else None,
            topology_dir_ok=bool(all(dirs_)) if dirs_ else False,
            max_step_mm=round(ms_mm, 3),
            max_out_ink_mm=round(mo_mm, 3),
            max_off_ink_step_mm=round(mo_mm, 3),
            start_err_mm=[round(v, 2) for v in se_s],
            end_err_mm=[round(v, 2) for v in se_e],
            start_end_err_max_mm=se_max_,
            path_length_mm=plen_,
        )

    if use_v40_dual:
        try:
            from .v40_direct_ref import build_v40_direct_strokes
            cand_b_out, v40_extra = build_v40_direct_strokes(
                reg_ref_paper, ink_mask, dist_c, ppm,
                g=g,
                topo_checker=_stroke_topology_check,
                r_max_mm=r_max_mm,
                knot_mm=float(finish_kw.get("knot_mm", 3.0)),
                ratio=float(finish_kw.get("ratio", 1.0)),
            )
            cl_b = set(v40_extra.get("closed_loop_strokes") or [])
            m_b = _measure_v40_metrics(cand_b_out, cl_b)
            cand_b_rep = dict(rep, **v40_extra, **m_b, status="OK", mode="V40_DIRECT_REF",
                              reference_strokes_matched=len(cand_b_out), warnings=list(warnings_list))
        except Exception:
            cand_b_out, cand_b_rep = None, None

    # kéo đầu/cuối mỗi nét tới đầu mút khung xương khi đầu mút ở gần (đốm đặt bút / đuôi nét)
    for w in walks:
        if not w:
            continue
        for pos in (0, -1):
            k, dr, s0, s1 = w[pos]
            e = g.edges[k]
            if pos == 0:
                node = e["u"] if dr > 0 else e["v"]
                gap = s0 if dr > 0 else ix.L[k] - s0
                if g.degree(node) == 1 and gap < max(4.0, 2.5 * float(np.max(e["r"])) / ppm):
                    w[0] = (k, dr, 0.0 if dr > 0 else ix.L[k], s1)
            else:
                node = e["v"] if dr > 0 else e["u"]
                gap = (ix.L[k] - s1) if dr > 0 else s1
                if g.degree(node) == 1 and gap < max(4.0, 2.5 * float(np.max(e["r"])) / ppm):
                    w[-1] = (k, dr, s0, ix.L[k] if dr > 0 else 0.0)
    # P3: lược bỏ vòng đi-lại thừa hoàn toàn trùng lặp (ví dụ bật qua lại ở giao điểm vòng kín chữ D)
    _simplify_redundant_detours(walks, ix)

    # P3 + P8.3 + V40-B: Nếu một nét chủ yếu đi trên một vòng kín tự khép (O, vòng o của Ơ, Ô — kể cả khi đồ thị
    # có thêm nhánh gai ngắn dính vào vòng) -> cắt chu trình tại điểm gần Qpaper[0] nhất, chọn chiều theo DẤU DIỆN TÍCH
    # CÓ HƯỚNG của nét mẫu, đi trọn 1 vòng khép kín mượt
    closed_loop_ref_indices: set = set()
    for wi, w in enumerate(walks):
        if not w:
            continue
        ref_i = walk_ref_idx[wi] - 1
        # Tìm cạnh tự khép (u == v) chủ đạo trong lượt đi w (hoặc trên đồ thị khớp Q_lp)
        edge_lens: Dict[int, float] = {}
        tot_w_len = 0.0
        for seg in w:
            dl_s = abs(seg[3] - seg[2])
            edge_lens[seg[0]] = edge_lens.get(seg[0], 0.0) + dl_s
            tot_w_len += dl_s
        loop_edges = [k_ for k_ in edge_lens if g.edges[k_]["u"] == g.edges[k_]["v"]]
        k0 = max(loop_edges, key=lambda k_: edge_lens[k_]) if loop_edges else None
        if k0 is not None and edge_lens[k0] >= 0.65 * ix.L[k0] and edge_lens[k0] >= 0.65 * max(tot_w_len, 1e-6):
            len_pos = sum(abs(seg[3] - seg[2]) for seg in w if seg[0] == k0 and seg[1] > 0)
            len_neg = sum(abs(seg[3] - seg[2]) for seg in w if seg[0] == k0 and seg[1] < 0)
            d0 = 1 if len_pos >= len_neg else -1
            e0_pts = g.edges[k0]["pts"] / ppm
            e0_s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(e0_pts, axis=0), axis=1))]
            if 0 <= ref_i < len(reg_ref_paper):
                Q_lp = reg_ref_paper[ref_i]
                # P8.3: chọn chiều vòng kín theo dấu diện tích có hướng của đường mẫu
                a_q = _signed_area(Q_lp)
                a_e = _signed_area(e0_pts)
                if abs(a_q) > 10.0 and abs(a_e) > 10.0:
                    d0 = 1 if (a_q * a_e) > 0 else -1
                j0 = int(np.argmin(np.linalg.norm(e0_pts - Q_lp[0], axis=1)))
                j1 = int(np.argmin(np.linalg.norm(e0_pts - Q_lp[-1], axis=1)))
                s_start = float(e0_s[j0])
                s_end_ref = float(e0_s[j1])
                closed_loop_ref_indices.add(ref_i)
            else:
                s_start = w[0][2]
                s_end_ref = s_start
            L0 = ix.L[k0]
            # V40-B V8: nếu vòng kín có 1 nhánh gai ngắn dính ngay nút đóng u0 (ví dụ đỉnh chữ O: sk_edges=2)
            # thì đi vào-ra nhánh gai đó tại nút u0 để giữ trọn IoU của V38 (0,985+) mà vẫn giữ se <= 4 mm!
            u0_lp = g.edges[k0]["u"]
            att_spurs = [
                k_sp for k_sp in g.incident(u0_lp)
                if k_sp != k0 and g.edges[k_sp]["u"] != g.edges[k_sp]["v"]
                and ix.L[k_sp] <= 26.0
                and g.degree(g.edges[k_sp]["v"] if g.edges[k_sp]["u"] == u0_lp else g.edges[k_sp]["u"]) == 1
            ]
            spur_segs = []
            for k_sp in att_spurs[:1]:
                e_sp = g.edges[k_sp]
                d_out = 1 if e_sp["u"] == u0_lp else -1
                L_sp = ix.L[k_sp]
                if d_out > 0:
                    spur_segs.extend([(k_sp, 1, 0.0, L_sp), (k_sp, -1, L_sp, 0.0)])
                else:
                    spur_segs.extend([(k_sp, -1, L_sp, 0.0), (k_sp, 1, 0.0, L_sp)])
            if d0 > 0:
                ov = (s_end_ref - s_start) % L0
                s_stop = s_end_ref if (ov <= 8.0 or ov >= L0 - 8.0) else s_start
                s_end_f = s_stop if s_stop < s_start - 1e-6 else s_start
                walks[wi] = [(k0, 1, s_start, L0)] + spur_segs + [(k0, 1, 0.0, s_end_f)]
            else:
                ov = (s_start - s_end_ref) % L0
                s_stop = s_end_ref if (ov <= 8.0 or ov >= L0 - 8.0) else s_start
                s_end_f = s_stop if s_stop > s_start + 1e-6 else s_start
                walks[wi] = [(k0, -1, s_start, 0.0)] + spur_segs + [(k0, -1, L0, s_end_f)]

    # phủ cạnh chính xác theo hợp khoảng [lo, hi] (không hụt trên vòng kín tự khép như O/Ơ)
    cov = _edge_cov_map(walks, ix)

    # P4.0: Cạnh song song chưa phủ (cùng cặp nút {u, v}):
    # (a) nếu cạnh song song k_par bị đi >= 2 lần (ví dụ D: e65/e72) -> thay lượt thứ 2 bằng k_u;
    # (b) nếu k_u dài > 15 mm còn k_par ngắn <= 15 mm (ví dụ H: e144 vs e6) -> đổi nét sang đi k_u, để P4 gộp k_par!
    for k_u, e_u in g.edges.items():
        if cov[k_u] >= 0.5 or e_u["u"] == e_u["v"]:
            continue
        pair = {e_u["u"], e_u["v"]}
        par_edges = [kp for kp, ep_ in g.edges.items() if kp != k_u and {ep_["u"], ep_["v"]} == pair]
        if not par_edges:
            continue
        swapped = False
        for kp in par_edges:
            seen_kp = 0
            for w in walks:
                for idx_s, (kk, dr, s0, s1) in enumerate(w):
                    if kk == kp and abs(s1 - s0) >= 0.85 * ix.L[kp]:
                        seen_kp += 1
                        if seen_kp >= 2:
                            ep_ = g.edges[kp]
                            ent_n = ep_["u"] if dr > 0 else ep_["v"]
                            d_new = 1 if e_u["u"] == ent_n else -1
                            w[idx_s] = (k_u, d_new, 0.0 if d_new > 0 else ix.L[k_u], ix.L[k_u] if d_new > 0 else 0.0)
                            swapped = True
                            break
                if swapped:
                    break
            if swapped:
                cov = _edge_cov_map(walks, ix)
                break
        if not swapped and ix.L[k_u] > 15.0:
            short_pars = [kp for kp in par_edges if ix.L[kp] <= 15.0 and cov.get(kp, 0.0) >= 0.85]
            for kp in short_pars:
                for w in walks:
                    for idx_s, (kk, dr, s0, s1) in enumerate(w):
                        if kk == kp and abs(s1 - s0) >= 0.85 * ix.L[kp]:
                            ep_ = g.edges[kp]
                            ent_n = ep_["u"] if dr > 0 else ep_["v"]
                            d_new = 1 if e_u["u"] == ent_n else -1
                            w[idx_s] = (k_u, d_new, 0.0 if d_new > 0 else ix.L[k_u], ix.L[k_u] if d_new > 0 else 0.0)
                            swapped = True
                            break
                    if swapped:
                        break
                if swapped:
                    cov = _edge_cov_map(walks, ix)
                    break

    # Nếu đầu/cuối nét dừng dang dở giữa một cạnh mở chưa phủ hết -> phủ nốt đoạn dư;
    # P8.3 (B): nếu kéo thẳng ra đầu mút làm sai số điểm cuối vượt 6 mm so với Qpaper[-1], đi ra rồi quay lại s1_l!
    # nếu vòng kín tự khép (u==v, ví dụ O/Ô/Ơ) đi gần hết vòng (0,70 <= cov < 1,0) -> khép nốt khe hở nhỏ (<= 85 mm)
    spur_in_out_mm = 0.0
    for wi, w in enumerate(walks):
        if not w:
            continue
        k_l, d_l, s0_l, s1_l = w[-1]
        e_l = g.edges[k_l]
        if e_l["u"] != e_l["v"] and 0.05 < cov[k_l] < 0.95:
            rem_l = (ix.L[k_l] - s1_l) if d_l > 0 else s1_l
            if rem_l > 1.0:
                s_far = ix.L[k_l] if d_l > 0 else 0.0
                ref_i = walk_ref_idx[wi] - 1
                do_return = False
                if 0 <= ref_i < len(reg_ref_paper):
                    p_cur, _ = _seg_points(ix, k_l, d_l, s0_l, s1_l)
                    p_far, _ = _seg_points(ix, k_l, d_l, s1_l, s_far)
                    q_end = reg_ref_paper[ref_i][-1]
                    if len(p_cur) and len(p_far):
                        d_cur = float(np.linalg.norm(p_cur[-1] - q_end))
                        d_far = float(np.linalg.norm(p_far[-1] - q_end))
                        if d_cur <= 6.0 and d_far > 6.0:
                            do_return = True
                if do_return:
                    w[-1] = (k_l, d_l, s0_l, s_far)
                    w.append((k_l, -d_l, s_far, s1_l))
                    spur_in_out_mm += float(rem_l)
                else:
                    w[-1] = (k_l, d_l, s0_l, s_far)
                cov = _edge_cov_map(walks, ix)
        elif e_l["u"] == e_l["v"] and 0.70 <= cov[k_l] < 0.995:
            gap_loop = (1.0 - cov[k_l]) * ix.L[k_l]
            if gap_loop <= 85.0:
                if w[0][0] == k_l:
                    s_target = w[0][2]
                else:
                    s_target = ix.L[k_l] if d_l > 0 else 0.0
                if (d_l > 0 and s1_l < s_target and (s_target - s1_l) <= 90.0) or (
                    d_l < 0 and s1_l > s_target and (s1_l - s_target) <= 90.0
                ):
                    w[-1] = (k_l, d_l, s0_l, s_target)
                    cov = _edge_cov_map(walks, ix)

    # P4: hỗ trợ chèn nhánh cụt và cầu (<= 15 mm) tại lần đầu bút đi qua nút gốc
    def _walk_visited_nodes(w) -> set:
        ns = set()
        for kk, dr, s0, s1 in w:
            ek = g.edges[kk]
            ent = ek["u"] if dr > 0 else ek["v"]
            ext = ek["v"] if dr > 0 else ek["u"]
            if abs(s0 - (0.0 if dr > 0 else ix.L[kk])) < 1e-6:
                ns.add(ent)
            if abs(s1 - (ix.L[kk] if dr > 0 else 0.0)) < 1e-6:
                ns.add(ext)
        return ns

    def _insert_out_and_back_at_node(edge_k: int, target_node: int, walks_list) -> bool:
        e_k = g.edges[edge_k]
        din = 1 if e_k["u"] == target_node else -1
        out_seg = (edge_k, din, 0.0 if din > 0 else ix.L[edge_k], ix.L[edge_k] if din > 0 else 0.0)
        back_seg = (edge_k, -din, ix.L[edge_k] if din > 0 else 0.0, 0.0 if din > 0 else ix.L[edge_k])
        for w in walks_list:
            for i, (kk, dr, s0, s1) in enumerate(w):
                ek = g.edges[kk]
                ext = ek["v"] if dr > 0 else ek["u"]
                full_end = abs(s1 - (ix.L[kk] if dr > 0 else 0.0)) < 1e-6
                if ext == target_node and full_end:
                    w[i + 1:i + 1] = [out_seg, back_seg]
                    return True
                ent = ek["u"] if dr > 0 else ek["v"]
                full_start = abs(s0 - (0.0 if dr > 0 else ix.L[kk])) < 1e-6
                if i == 0 and ent == target_node and full_start:
                    w[0:0] = [out_seg, back_seg]
                    return True
        return False

    spurs_in, bridges_in, left = 0, 0, []
    long_uncovered_bridges: List[Dict[str, Any]] = []
    # Tạo mặt nạ mực đã phủ bởi walks hiện tại (dùng để kiểm tra gai nhỏ < 0,5*r_max có đóng góp mực riêng >= 15 mm² hay không)
    walks_cov_mask = None

    def _edge_excl_ink_mm2(edge_k: int) -> float:
        nonlocal walks_cov_mask
        if walks_cov_mask is None:
            cm = np.zeros((H_im, W_im), np.uint8)
            for w_ in walks:
                for kk_, dr_, s0_, s1_ in w_:
                    p_, r_ = _seg_points(ix, kk_, dr_, s0_, s1_)
                    for (xm_, ym_), rm_ in zip(p_, r_):
                        cv2.circle(cm, (int(round(xm_ * ppm)), int(round(ym_ * ppm))),
                                   max(int(round(rm_ * ppm)), 1), 1, -1)
            walks_cov_mask = (cm > 0) & ink_bool
        ek_ = g.edges[edge_k]
        em = np.zeros((H_im, W_im), np.uint8)
        for (x_px, y_px), r_px in zip(ek_["pts"], ek_["r"]):
            cv2.circle(em, (int(round(x_px)), int(round(y_px))), max(int(round(r_px)), 1), 1, -1)
        return float(((em > 0) & ink_bool & ~walks_cov_mask).sum()) / (ppm * ppm)

    for k, e in g.edges.items():
        if cov[k] >= 0.5:
            continue
        leaf = [n for n in (e["u"], e["v"]) if g.degree(n) == 1]
        root = [n for n in (e["u"], e["v"]) if g.degree(n) >= 2]
        placed = False
        # P4.1: Nhánh cụt chạm nút mà nét đi qua -> đi vào rồi quay ra (bỏ gai li ti < 0,5*r_max CHỈ KHI mực riêng < 15 mm²,
        # tránh bỏ ở P4.1 rồi bị P4.3 biến thành nét thừa như chữ N)
        if len(leaf) == 1 and len(root) == 1:
            is_sig_spur = (ix.L[k] >= 0.5 * float(np.max(e["r"])) / ppm) or (_edge_excl_ink_mm2(k) >= 15.0)
            if is_sig_spur and _insert_out_and_back_at_node(k, root[0], walks):
                placed = True
                spurs_in += 1
                spur_in_out_mm += float(ix.L[k])
                cov[k] = 1.0
        # P4.2 + P8.4: Nhánh cầu (cả 2 đầu bậc >= 2 nằm trên đường nét): <= 30 mm (hấp thụ cả vòng móc Ư 21,7/25,6 mm) -> đi hết cầu rồi quay lại
        elif len(root) == 2 and e["u"] != e["v"]:
            u_n, v_n = e["u"], e["v"]
            both_on_walk = any((u_n in _walk_visited_nodes(w) and v_n in _walk_visited_nodes(w)) for w in walks)
            if both_on_walk and ix.L[k] <= 30.0:
                if _insert_out_and_back_at_node(k, u_n, walks) or _insert_out_and_back_at_node(k, v_n, walks):
                    placed = True
                    bridges_in += 1
                    spur_in_out_mm += float(ix.L[k])
                    cov[k] = 1.0
            elif both_on_walk and ix.L[k] > 30.0:
                long_uncovered_bridges.append(dict(edge=int(k), length_mm=round(float(ix.L[k]), 1)))
        if not placed:
            left.append(k)
    polys = []
    raw_gap_splits = 0
    for wi, (w, ref_no) in enumerate(zip(walks, walk_ref_idx)):
        sub_P: List[np.ndarray] = []
        sub_R: List[np.ndarray] = []
        sub_edges: List[int] = []
        prev_ext_node = None

        def _flush_sub(r_no: Optional[int]):
            if not sub_P:
                return
            P_a = np.vstack(sub_P)
            R_a = np.r_[tuple(sub_R)]
            keep = np.r_[True, np.linalg.norm(np.diff(P_a, axis=0), axis=1) > 1e-6]
            if keep.sum() >= 2:
                polys.append(dict(xy=P_a[keep], r=R_a[keep], span=None, run=len(polys),
                                  edges=list(sub_edges), reference_stroke=r_no))

        for k, dr, s0, s1 in w:
            p, r = _seg_points(ix, k, dr, s0, s1)
            e_cur = g.edges[k]
            cur_ent_node = e_cur["u"] if dr > 0 else e_cur["v"]
            cur_ext_node = e_cur["v"] if dr > 0 else e_cur["u"]
            if sub_P and len(p):
                gap_mm = float(np.linalg.norm(sub_P[-1][-1] - p[0]))
                if gap_mm < 1e-6:
                    p, r = p[1:], r[1:]
                elif gap_mm > 1.2:
                    # P1: chỉ cho phép nối qua nút gộp nằm hoàn toàn trong mực; ngoài mực -> tách nét, cấm dây cung
                    shared_ok = (prev_ext_node is not None and prev_ext_node == cur_ent_node
                                 and _segment_inside_ink(sub_P[-1][-1], p[0]))
                    if shared_ok:
                        n_br = max(int(math.ceil(gap_mm / 0.5)), 2)
                        t_br = np.linspace(0.0, 1.0, n_br + 1)[1:-1]
                        p_br = sub_P[-1][-1][None, :] + (p[0] - sub_P[-1][-1])[None, :] * t_br[:, None]
                        uv_br = np.clip(np.round(p_br * ppm).astype(int), [0, 0], [W_im - 1, H_im - 1])
                        r_br = np.maximum(dist_c[uv_br[:, 1], uv_br[:, 0]] / ppm, 0.5)
                        sub_P.append(p_br)
                        sub_R.append(r_br)
                    else:
                        warnings_list.append(f"RAW_GAP_SPLIT({gap_mm:.1f}mm)")
                        raw_gap_splits += 1
                        _flush_sub(ref_no)
                        sub_P, sub_R, sub_edges = [], [], []
            if len(p):
                sub_P.append(p)
                sub_R.append(r)
                sub_edges.append(k)
            prev_ext_node = cur_ext_node
        _flush_sub(ref_no)

    # P4.3: Nét thừa còn lại chỉ được giữ nếu phần mực đóng góp riêng >= 15 mm²; nhỏ hơn thì bỏ
    extra = 0
    dropped_extra: List[Dict[str, Any]] = []
    if left:
        covered_ink = np.zeros((H_im, W_im), np.uint8)
        for po in polys:
            for (x_mm, y_mm), r_mm in zip(po["xy"], po["r"]):
                cv2.circle(covered_ink, (int(round(x_mm * ppm)), int(round(y_mm * ppm))),
                           max(int(round(r_mm * ppm)), 1), 1, -1)
        cov_mask = (covered_ink > 0) & ink_bool
        for k in left:
            e = g.edges[k]
            edge_ink = np.zeros((H_im, W_im), np.uint8)
            for (x_px, y_px), r_px in zip(e["pts"], e["r"]):
                cv2.circle(edge_ink, (int(round(x_px)), int(round(y_px))),
                           max(int(round(r_px)), 1), 1, -1)
            excl_mm2 = float(((edge_ink > 0) & ink_bool & ~cov_mask).sum()) / (ppm * ppm)
            if excl_mm2 < 15.0:
                dropped_extra.append(dict(edge=int(k), length_mm=round(float(ix.L[k]), 1),
                                          exclusive_ink_mm2=round(excl_mm2, 1)))
                continue
            dr = 1 if float(e["r"][0]) >= float(e["r"][-1]) else -1
            p, r = _seg_points(ix, k, dr, 0.0 if dr > 0 else ix.L[k], ix.L[k] if dr > 0 else 0.0)
            polys.append(dict(xy=p, r=r, span=None, run=len(polys), edges=[k], reference_stroke=None))
            cov_mask |= (edge_ink > 0) & ink_bool
            extra += 1
    # P8.3: Ghép nét robot <-> nét mẫu bằng Hungarian theo Chamfer trước khi đo sai số đầu/cuối và topo
    def _eval_start_end(items_list: List[Dict[str, Any]]) -> Tuple[List[float], List[float]]:
        s_errs: List[float] = []
        e_errs: List[float] = []
        if len(items_list) == len(reg_ref_paper) and len(items_list) >= 1:
            rob_xy = [np.asarray(it["xy"], float) for it in items_list]
            mapping = _hungarian_match_strokes(rob_xy, reg_ref_paper)
            for ri_idx, qi_idx in enumerate(mapping):
                if 0 <= qi_idx < len(reg_ref_paper):
                    P_it = rob_xy[ri_idx]
                    Q_it = reg_ref_paper[qi_idx]
                    s_errs.append(float(np.linalg.norm(P_it[0] - Q_it[0])))
                    if qi_idx in closed_loop_ref_indices:
                        # P8.3 vòng kín (O, vòng Ơ/Ô): điểm cuối khép kín về đầu vòng
                        e_errs.append(float(min(np.linalg.norm(P_it[-1] - P_it[0]), np.linalg.norm(P_it[-1] - Q_it[-1]))))
                    else:
                        e_errs.append(float(np.linalg.norm(P_it[-1] - Q_it[-1])))
                else:
                    s_errs.append(float("inf"))
                    e_errs.append(float("inf"))
            return s_errs, e_errs
        for si, Qpaper in enumerate(reg_ref_paper):
            cand = [it for it in items_list if it.get("reference_stroke") == si + 1]
            if cand:
                s_errs.append(float(np.linalg.norm(cand[0]["xy"][0] - Qpaper[0])))
                if si in closed_loop_ref_indices:
                    e_errs.append(float(min(np.linalg.norm(cand[-1]["xy"][-1] - cand[0]["xy"][0]),
                                            np.linalg.norm(cand[-1]["xy"][-1] - Qpaper[-1]))))
                else:
                    e_errs.append(float(np.linalg.norm(cand[-1]["xy"][-1] - Qpaper[-1])))
            else:
                s_errs.append(float("inf"))
                e_errs.append(float("inf"))
        return s_errs, e_errs

    start_errs_pre, end_errs_pre = _eval_start_end(polys)
    # P8.5 + P8.3 + V40-B: dùng _finish_polylines_v39; khi v40_direct=False (ứng viên P8d nguyên bản) giữ nguyên extend_ends P8d!
    out = _finish_polylines_v39(
        polys, ink_mask, dist_c, ppm, rep, r_max_mm=r_max_mm,
        reg_ref_paper=(reg_ref_paper if use_v40_dual else None),
        closed_loop_indices=closed_loop_ref_indices,
        **finish_kw,
    )
    if use_v40_dual and out:
        from .v40_direct_ref import _detect_and_strip_tiny_loops, _repair_ink_continuity, fill_uncovered_blobs_inout
        from scipy.ndimage import distance_transform_edt as _edt_v40
        _, _near_yx_a = _edt_v40(~ink_bool, return_indices=True)
        any_geom_changed = False
        for o_i, o in enumerate(out):
            ref_i = (int(o["reference_stroke"]) - 1) if o.get("reference_stroke") is not None else o_i
            q_ref_o = reg_ref_paper[ref_i] if (0 <= ref_i < len(reg_ref_paper)) else None
            p_cur = np.asarray(o["xy"], float)
            p_clean, n_lp_a = _detect_and_strip_tiny_loops(p_cur, ink_bool, dist_c, ppm, ref_pts=q_ref_o)
            max_st_cur = float(np.linalg.norm(np.diff(p_clean, axis=0), axis=1).max()) if len(p_clean) >= 2 else 0.0
            if n_lp_a > 0 or max_st_cur > 0.95:
                any_geom_changed = True
                p_clean = _repair_ink_continuity(p_clean, ink_bool, dist_c, ppm, near_yx=_near_yx_a, max_step_mm=0.80)
                uv_c = np.clip(np.round(p_clean * ppm).astype(int), [0, 0], [W_im - 1, H_im - 1])
                r_c = np.maximum(dist_c[uv_c[:, 1], uv_c[:, 0]] / ppm, 0.5)
                if r_max_mm is not None:
                    r_c = np.minimum(r_c, float(r_max_mm))
                o["xy"], o["r"] = p_clean, r_c
            else:
                o["xy"], o["r"] = _densify_in_ink_cusps(o["xy"], o["r"], ink_bool, dist_c, ppm)
        if any_geom_changed and bool(finish_kw.get("optimize", True)):
            Rn_a, _ = optimize_widths_knots(
                [o["xy"] for o in out], [o["r"] for o in out], ink_mask, ppm,
                ratio=float(finish_kw.get("ratio", 1.0)), r_max_mm=r_max_mm,
                knot_mm=float(finish_kw.get("knot_mm", 3.0)),
            )
            for o, r_ in zip(out, Rn_a):
                o["r"] = r_
        # V40-B V8: Thử lấp các đốm mực thiếu >= 8 mm² trên bản sao ứng viên A; CHỈ GIỮ nếu IoU theo độ dốc
        # tăng thực sự (> +0,001) và không tăng số lỗi hình học (tránh làm tụt G, D, Ư!).
        if len(out) == len(reg_ref_paper):
            m_pre_bf = _measure_v40_metrics(out, closed_loop_ref_indices)
            _, fails_pre_bf = check_v40_criteria(dict(rep, **m_pre_bf, status="OK"), v38_iou=None)
            cl_flags_a = [i in closed_loop_ref_indices for i in range(len(out))]
            P_bf, R_bf, n_bf = fill_uncovered_blobs_inout(
                [o["xy"] for o in out], [o["r"] for o in out], reg_ref_paper, cl_flags_a,
                ink_mask, dist_c, ppm, topo_checker=_stroke_topology_check,
                r_max_mm=r_max_mm, knot_mm=float(finish_kw.get("knot_mm", 3.0)),
                ratio=float(finish_kw.get("ratio", 1.0)), min_blob_mm2=8.0, max_iters=6,
            )
            if n_bf > 0:
                cand_bf = []
                for o_i, (o, p_b, r_b) in enumerate(zip(out, P_bf, R_bf)):
                    ref_i = (int(o["reference_stroke"]) - 1) if o.get("reference_stroke") is not None else o_i
                    q_ref_o = reg_ref_paper[ref_i] if (0 <= ref_i < len(reg_ref_paper)) else None
                    p_b, _ = _detect_and_strip_tiny_loops(p_b, ink_bool, dist_c, ppm, ref_pts=q_ref_o)
                    p_b = _repair_ink_continuity(p_b, ink_bool, dist_c, ppm, near_yx=_near_yx_a, max_step_mm=0.80)
                    uv_b = np.clip(np.round(p_b * ppm).astype(int), [0, 0], [W_im - 1, H_im - 1])
                    r_b2 = np.maximum(dist_c[uv_b[:, 1], uv_b[:, 0]] / ppm, 0.5)
                    if r_max_mm is not None:
                        r_b2 = np.minimum(r_b2, float(r_max_mm))
                    cand_bf.append(dict(o, xy=p_b, r=r_b2))
                if bool(finish_kw.get("optimize", True)):
                    Rn_b2, _ = optimize_widths_knots(
                        [o["xy"] for o in cand_bf], [o["r"] for o in cand_bf], ink_mask, ppm,
                        ratio=float(finish_kw.get("ratio", 1.0)), r_max_mm=r_max_mm,
                        knot_mm=float(finish_kw.get("knot_mm", 3.0)),
                    )
                    for o, r_ in zip(cand_bf, Rn_b2):
                        o["r"] = r_
                m_post_bf = _measure_v40_metrics(cand_bf, closed_loop_ref_indices)
                _, fails_post_bf = check_v40_criteria(dict(rep, **m_post_bf, status="OK"), v38_iou=None)
                if (len(fails_post_bf) <= len(fails_pre_bf)
                        and float(m_post_bf["final_ink_iou"]) > float(m_pre_bf["final_ink_iou"]) + 0.001):
                    out = cand_bf
    else:
        for o in out:
            o["xy"], o["r"] = _densify_in_ink_cusps(o["xy"], o["r"], ink_bool, dist_c, ppm)
    # IoU mực thật sau cả tối ưu bề rộng lẫn extend_ends
    sim_mask = np.zeros((H_im, W_im), np.uint8)
    for o in out:
        for (x_mm, y_mm), r_mm in zip(o["xy"], o["r"]):
            cv2.circle(sim_mask, (int(round(x_mm * ppm)), int(round(y_mm * ppm))),
                       max(int(round(r_mm * ppm)), 1), 1, -1)
    sim_b = sim_mask > 0
    inter_px = int((sim_b & ink_bool).sum())
    union_px = int((sim_b | ink_bool).sum())
    final_ink_iou = round(float(inter_px / max(union_px, 1)), 4)
    # P1: kiểm tra bước lớn nhất giữa 2 điểm liên tiếp (<= 1,5 mm) và dây cung ra ngoài mực
    max_step_mm = 0.0
    max_off_ink_step_mm = 0.0
    for o in out:
        xy = np.asarray(o["xy"], float)
        if len(xy) >= 2:
            dxy = np.linalg.norm(np.diff(xy, axis=0), axis=1)
            ms = float(dxy.max())
            if ms > max_step_mm:
                max_step_mm = ms
            big = np.flatnonzero(dxy > 1.2)
            for bi in big:
                if not _segment_inside_ink(xy[bi], xy[bi + 1]):
                    max_off_ink_step_mm = max(max_off_ink_step_mm, float(dxy[bi]))
    # P8.3: sai số điểm đầu / điểm cuối sau extend_ends (đã ghép Hungarian)
    start_errs, end_errs = _eval_start_end(out)
    # P8.2: kiểm topo (Spearman thứ tự + chiều đi trùng mẫu) trên đường khung xương gốc (trước extend_ends)
    topo_rhos: List[float] = []
    topo_dirs: List[bool] = []
    if len(polys) == len(reg_ref_paper) and len(polys) >= 1:
        mapping_t = _hungarian_match_strokes([np.asarray(po["xy"], float) for po in polys], reg_ref_paper)
        for ri_idx, qi_idx in enumerate(mapping_t):
            if 0 <= qi_idx < len(reg_ref_paper):
                rho_s, dir_s = _stroke_topology_check(
                    np.asarray(polys[ri_idx]["xy"], float), reg_ref_paper[qi_idx],
                    is_closed_loop=(qi_idx in closed_loop_ref_indices),
                )
                topo_rhos.append(rho_s)
                topo_dirs.append(dir_s)
    topo_spearman_min = round(min(topo_rhos), 4) if topo_rhos else None
    topo_dir_ok = bool(all(topo_dirs)) if topo_dirs else False

    # Đo đi lại chính xác TRONG TỪNG NÉT theo trùng khoảng [lo, hi] (nét 2 cắt ngang nét 1 như K/X/Đ không phải đi lại!)
    retrace = 0.0
    for w in walks:
        seen_iv: Dict[int, List[Tuple[float, float]]] = {}
        for k, dr, s0, s1 in w:
            lo, hi = min(s0, s1), max(s0, s1)
            retrace += _interval_overlap_len(seen_iv.get(k, []), lo, hi)
            seen_iv.setdefault(k, []).append((lo, hi))
    path_len_mm = round(sum(float(np.linalg.norm(np.diff(o["xy"], axis=0), axis=1).sum()) for o in out), 1)
    rself_strict = round(float(retrace_meta.get("ref_self_retrace_mm", 0.0)), 1)
    rself_tol = round(float(retrace_meta.get("ref_self_retrace_tol_mm", rself_strict)), 1)
    ret_allowed = round(max(10.0, rself_tol + float(spur_in_out_mm) + 0.15 * float(path_len_mm)), 1)
    if path_len_mm > 0 and retrace > 0.35 * path_len_mm:
        warnings_list.append(f"HIGH_RETRACE_OVER_35PCT({retrace:.1f}/{path_len_mm:.1f}mm)")

    # Phủ khung xương (theo chiều dài cạnh và trung bình cạnh; các nhánh nhỏ bị lọc < 15 mm² không tính thành nét thừa)
    tot_len_sk = sum(ix.L.values())
    cov_len = sum(min(cov[k], 1.0) * ix.L[k] for k in g.edges) / max(tot_len_sk, 1e-6)
    disc_splits = sum(1 for w_ in warnings_list if w_.startswith("DISCONNECTED_SPLIT")) + raw_gap_splits
    chord_fail = (max_step_mm > 1.5) or (max_off_ink_step_mm > 1.5)
    se_pre_max = (round(max(start_errs_pre + end_errs_pre), 2)
                  if (start_errs_pre and all(math.isfinite(v) for v in start_errs_pre + end_errs_pre)) else None)
    se_post_max = (round(max(start_errs + end_errs), 2)
                   if (start_errs and all(math.isfinite(v) for v in start_errs + end_errs)) else None)
    rep.update(
        status="FAIL_CHORD_JUMP" if chord_fail else "OK",
        strokes=len(out),
        reference_strokes_matched=len(walks),
        closed_loop_strokes=sorted(closed_loop_ref_indices),
        spurs_in_out=spurs_in,
        bridges_in_out=bridges_in,
        spur_in_out_mm=round(float(spur_in_out_mm), 1),
        long_uncovered_bridges=long_uncovered_bridges,
        dropped_small_extra=dropped_extra,
        extra_strokes=extra,
        edge_coverage=round(float(cov_len), 3),
        edge_coverage_unweighted=round(float(np.mean([min(v, 1.0) for v in cov.values()])), 3),
        final_ink_iou=final_ink_iou,
        intended_retrace_mm=round(retrace, 1),
        ref_self_retrace_mm=rself_strict,
        ref_self_retrace_tol_mm=rself_tol,
        retrace_allowed_mm=ret_allowed,
        topology_spearman_per_stroke=topo_rhos,
        topology_spearman_min=topo_spearman_min,
        topology_dir_ok=topo_dir_ok,
        max_step_mm=round(max_step_mm, 3),
        max_off_ink_step_mm=round(max_off_ink_step_mm, 3),
        disconnected_splits=disc_splits,
        warnings=warnings_list,
        start_err_pre_extend_mm=[round(v, 2) if math.isfinite(v) else None for v in start_errs_pre],
        end_err_pre_extend_mm=[round(v, 2) if math.isfinite(v) else None for v in end_errs_pre],
        start_end_err_pre_extend_max_mm=se_pre_max,
        start_err_mm=[round(v, 2) if math.isfinite(v) else None for v in start_errs],
        end_err_mm=[round(v, 2) if math.isfinite(v) else None for v in end_errs],
        start_end_err_max_mm=se_post_max,
        path_length_mm=path_len_mm,
    )
    if use_v40_dual:
        from .v40_direct_ref import _detect_and_strip_tiny_loops, _repair_ink_continuity, reorient_runs_to_ref
        from scipy.ndimage import distance_transform_edt as _edt_p8d
        _, _near_yx_p8d = _edt_p8d(~ink_bool, return_indices=True)

        # V40-C Part (1): Xây dựng thêm ứng viên P8d (đồ thị trục giữa với extend_ends đầy đủ như P8d + diệt vòng lạ + sửa bước)
        # để khi ứng viên V40 chính trượt ngưỡng thì chọn ứng viên tốt nhất (D 1/1, G 1/1, Đ 2/2, Ư 2/2...) thay vì rơi thẳng về V38 nhiều nét!
        cand_p8d_out: List[Dict[str, Any]] = []
        try:
            rep_p8d_tmp: Dict[str, Any] = {}
            out_p8d = _finish_polylines_v39(
                polys, ink_mask, dist_c, ppm, rep_p8d_tmp, r_max_mm=r_max_mm,
                reg_ref_paper=None, closed_loop_indices=closed_loop_ref_indices,
                **finish_kw,
            )
            any_p8d_chg = False
            for o_i, o in enumerate(out_p8d):
                ref_i = (int(o["reference_stroke"]) - 1) if o.get("reference_stroke") is not None else o_i
                q_ref_o = reg_ref_paper[ref_i] if (0 <= ref_i < len(reg_ref_paper)) else None
                p_cur = np.asarray(o["xy"], float)
                p_cl, n_lp_p = _detect_and_strip_tiny_loops(p_cur, ink_bool, dist_c, ppm, ref_pts=q_ref_o)
                ms_p = float(np.linalg.norm(np.diff(p_cl, axis=0), axis=1).max()) if len(p_cl) >= 2 else 0.0
                if n_lp_p > 0 or ms_p > 0.95:
                    any_p8d_chg = True
                    p_cl = _repair_ink_continuity(p_cl, ink_bool, dist_c, ppm, near_yx=_near_yx_p8d, max_step_mm=0.80)
                    uv_p = np.clip(np.round(p_cl * ppm).astype(int), [0, 0], [W_im - 1, H_im - 1])
                    r_p = np.maximum(dist_c[uv_p[:, 1], uv_p[:, 0]] / ppm, 0.5)
                    if r_max_mm is not None:
                        r_p = np.minimum(r_p, float(r_max_mm))
                    o["xy"], o["r"] = p_cl, r_p
                else:
                    o["xy"], o["r"] = _densify_in_ink_cusps(o["xy"], o["r"], ink_bool, dist_c, ppm)
            if any_p8d_chg and bool(finish_kw.get("optimize", True)):
                Rn_p, _ = optimize_widths_knots(
                    [o["xy"] for o in out_p8d], [o["r"] for o in out_p8d], ink_mask, ppm,
                    ratio=float(finish_kw.get("ratio", 1.0)), r_max_mm=r_max_mm,
                    knot_mm=float(finish_kw.get("knot_mm", 3.0)),
                )
                for o, r_ in zip(out_p8d, Rn_p):
                    o["r"] = r_
            if len(out_p8d) == len(reg_ref_paper):
                out_p8d, _ = reorient_runs_to_ref(out_p8d, reg_ref_paper, ink_bool, dist_c, ppm)
            cand_p8d_out = out_p8d
        except Exception:
            cand_p8d_out = []

        # V40-C Part (2): Áp dụng đổi thứ tự/chiều thuần túy (không đổi hình học) cho ứng viên A nếu số nét = mẫu
        if len(out) == len(reg_ref_paper):
            out, _ = reorient_runs_to_ref(out, reg_ref_paper, ink_bool, dist_c, ppm)

        # Đóng gói đầy đủ tập ứng viên [A, P8d, P8d_exact (nếu RBF mịn đã chạy), B] vào rep["v40c_pool"]
        v40c_pool: List[Dict[str, Any]] = []
        if out:
            v40c_pool.append(dict(mode="V40_GRAPH_MEDIAL", runs=[dict(xy=o["xy"], r=o["r"], reference_stroke=o.get("reference_stroke")) for o in out]))
        if cand_p8d_out:
            v40c_pool.append(dict(mode="V40_P8D_MEDIAL", runs=[dict(xy=o["xy"], r=o["r"], reference_stroke=o.get("reference_stroke")) for o in cand_p8d_out]))
        # Luôn bổ sung ứng viên P8d nguyên bản (trước RBF mịn & không cắt extend_ends) vào tập chọn V40-C
        # để khi đường V40 chính trượt ngưỡng thì giữ được đường P8d tốt nhất (D 1/1, G 1/1, Đ 2/2, Ư 2/2...)!
        try:
            p8d_ex_out, _ = reference_runs(
                D, ink_mask, ppm=ppm, r_max_mm=r_max_mm, use_cache=False,
                v40_direct=False, v40_fine_rbf=False, **finish_kw,
            )
            if p8d_ex_out:
                v40c_pool.append(dict(mode="V40_P8D_EXACT", runs=[dict(xy=o["xy"], r=o["r"], reference_stroke=o.get("reference_stroke")) for o in p8d_ex_out]))
        except Exception:
            pass
        if cand_b_out:
            v40c_pool.append(dict(mode="V40_DIRECT_REF", runs=[dict(xy=o["xy"], r=o["r"], reference_stroke=o.get("reference_stroke")) for o in cand_b_out]))

        # Bổ sung đầy đủ chỉ số Mục 4 V40 cho ứng viên A (đồ thị trục giữa) rồi so với ứng viên B (trực tiếp mẫu)
        m_a = _measure_v40_metrics(out, closed_loop_ref_indices)
        rep.update(
            m_a,
            v40_direct=True,
            mode="V40_GRAPH_MEDIAL",
            candidate_a_iou=m_a["final_ink_iou"],
            candidate_b_iou=cand_b_rep["final_ink_iou"] if cand_b_rep else None,
            v40c_pool=v40c_pool,
        )
        ok_a, fails_a = check_v40_criteria(rep, v38_iou=None)
        if cand_b_out and cand_b_rep:
            ok_b, fails_b = check_v40_criteria(cand_b_rep, v38_iou=None)
            pick_b = False
            if ok_b and not ok_a:
                pick_b = True
            elif ok_b and ok_a:
                if float(cand_b_rep["final_ink_iou"]) > float(rep["final_ink_iou"]) + 0.001:
                    pick_b = True
            elif (not ok_a) and (not ok_b):
                if (len(fails_b) < len(fails_a)) or (
                    len(fails_b) == len(fails_a)
                    and float(cand_b_rep["final_ink_iou"]) > float(rep["final_ink_iou"]) + 0.002
                ):
                    pick_b = True
            if pick_b:
                cand_b_rep["candidate_a_iou"] = m_a["final_ink_iou"]
                cand_b_rep["candidate_a_fails"] = fails_a
                cand_b_rep["candidate_b_iou"] = cand_b_rep["final_ink_iou"]
                cand_b_rep["v40c_pool"] = v40c_pool
                out, rep = cand_b_out, cand_b_rep
            else:
                rep["candidate_b_fails"] = fails_b
    if cache_key is not None:
        _save_disk_cache(D, cache_key, out, rep)
    return out, rep


def join_s_v38_one_stroke(
    D: Dict[str, Any],
    ink_mask: np.ndarray,
    video_runs: List[np.ndarray],
    spans: List[Any],
    ppm: float = 4.0,
    tol_mm: float = 1.0,
    min_cov: float = 0.5,
    max_join_mm: float = 20.0,
    r_max_mm: Optional[float] = None,
    use_cache: bool = True,
    **finish_kw,
) -> Tuple[List[Dict[str, Any]], Dict[str, Any]]:
    """V39 P6 — Chữ S (chưa có ảnh mẫu đường đi): nối các nét V38 theo đúng thứ tự video thành 1 nét duy nhất
    bằng đường ngắn nhất trên đồ thị khung xương (đi lại trên mực), CHỈ KHI mỗi đoạn nối <= max_join_mm (20 mm).
    Đánh dấu PROVISIONAL."""
    import cv2
    key = letter_key(D) or "S"
    rep: Dict[str, Any] = dict(
        version=REF_VERSION,
        letter=key,
        mode="PROVISIONAL_S_GRAPH_JOINED",
        provisional=True,
        ref_source="PROVISIONAL_V38_VIDEO_ORDER_GRAPH_JOIN",
        ref_strokes=1,
    )
    vruns = [np.asarray(v, float) for v in video_runs]
    extra_sig = dict(
        tol_mm=tol_mm, min_cov=min_cov, max_join_mm=max_join_mm,
        runs=[(len(v), round(float(v[0, 0]), 2), round(float(v[-1, 0]), 2)) if len(v) else (0, 0.0, 0.0) for v in vruns],
    )
    cache_key = _make_cache_key("S_JOIN", key, ink_mask, ppm, r_max_mm, finish_kw, extra=extra_sig) if use_cache else None
    if cache_key is not None:
        cached = _load_disk_cache(D, cache_key)
        if cached is not None:
            return cached

    g, rep_g = build_skeleton(ink_mask, ppm, r_max_mm=r_max_mm)
    dist_c = rep_g.pop("dist")
    rep_g.pop("mask")
    rep.update(skeleton=rep_g)
    if not g.edges:
        rep["status"] = "NO_SKELETON"
        return [], rep
    ink_bool = np.asarray(ink_mask) > 0
    H_im, W_im = ink_bool.shape
    assign = _assign_edges(g, vruns, ppm, tol_mm=tol_mm, min_cov=min_cov)
    trails, rep2 = plan_trails(g, assign, ppm)
    if not trails:
        rep["status"] = "NO_TRAILS"
        return [], rep

    ix = _EdgeIndex(g, ppm)
    merged = _Trail(trails[0].run, trails[0].t)
    for k, d in trails[0].items:
        merged.append(g, k, d)
    join_lengths: List[float] = []
    for ti in range(1, len(trails)):
        nxt = trails[ti]
        if not nxt.items:
            continue
        if merged.end == nxt.start:
            join_lengths.append(0.0)
            for k, d in nxt.items:
                merged.append(g, k, d)
            continue
        path = ix.node_path(merged.end, nxt.start)
        if not path:
            rep.update(status="FAIL_S_DISCONNECTED", v38_trails=len(trails), join_lengths_mm=join_lengths)
            return [], rep
        L_join = sum(ix.L[k] for k, _ in path)
        if L_join > float(max_join_mm) + 1e-6:
            rep.update(
                status="FAIL_S_JOIN_TOO_LONG",
                v38_trails=len(trails),
                join_lengths_mm=join_lengths + [round(float(L_join), 2)],
                join_length_mm=round(float(sum(join_lengths) + L_join), 2),
            )
            return [], rep
        join_lengths.append(round(float(L_join), 2))
        for k, d in path:
            merged.append(g, k, d)
        for k, d in nxt.items:
            merged.append(g, k, d)

    P, R = trail_polyline(g, merged, ppm)
    if len(P) < 2:
        rep["status"] = "EMPTY_POLYLINE"
        return [], rep
    polys = [dict(xy=P, r=R, span=None, run=0, edges=[k for k, _ in merged.items], reference_stroke=1)]
    out = finish_polylines(polys, ink_mask, dist_c, ppm, rep, r_max_mm=r_max_mm, **finish_kw)
    for o in out:
        o["xy"], o["r"] = _densify_in_ink_cusps(o["xy"], o["r"], ink_bool, dist_c, ppm)

    def _segment_inside_ink_s(a_mm: np.ndarray, b_mm: np.ndarray) -> bool:
        L_ab = float(np.linalg.norm(b_mm - a_mm))
        n_s = max(int(math.ceil(L_ab / 0.5)), 2)
        t_s = np.linspace(0.0, 1.0, n_s + 1)
        pts = a_mm[None, :] + (b_mm - a_mm)[None, :] * t_s[:, None]
        uv = np.round(pts * ppm).astype(int)
        ok = (uv[:, 0] >= 0) & (uv[:, 0] < W_im) & (uv[:, 1] >= 0) & (uv[:, 1] < H_im)
        if not ok.all():
            return False
        return bool(ink_bool[uv[:, 1], uv[:, 0]].all())

    sim_mask = np.zeros((H_im, W_im), np.uint8)
    max_step_mm = 0.0
    max_off_ink_step_mm = 0.0
    for o in out:
        xy = np.asarray(o["xy"], float)
        for (x_mm, y_mm), r_mm in zip(xy, o["r"]):
            cv2.circle(sim_mask, (int(round(x_mm * ppm)), int(round(y_mm * ppm))),
                       max(int(round(r_mm * ppm)), 1), 1, -1)
        if len(xy) >= 2:
            dxy = np.linalg.norm(np.diff(xy, axis=0), axis=1)
            max_step_mm = max(max_step_mm, float(dxy.max()))
            for bi in np.flatnonzero(dxy > 1.2):
                if not _segment_inside_ink_s(xy[bi], xy[bi + 1]):
                    max_off_ink_step_mm = max(max_off_ink_step_mm, float(dxy[bi]))
    sim_b = sim_mask > 0
    final_ink_iou = round(float((sim_b & ink_bool).sum() / max((sim_b | ink_bool).sum(), 1)), 4)
    visited_edges = {k for k, _ in merged.items}
    tot_len_sk = sum(ix.L.values())
    cov_len = sum(ix.L[k] for k in visited_edges if k in ix.L) / max(tot_len_sk, 1e-6)
    tot_join = float(sum(join_lengths))
    chord_fail = (max_step_mm > 1.5) or (max_off_ink_step_mm > 1.5)
    rep.update(
        rep2,
        status="FAIL_CHORD_JUMP" if chord_fail else "OK",
        strokes=len(out),
        v38_trails=len(trails),
        join_lengths_mm=join_lengths,
        join_length_mm=round(tot_join, 1),
        intended_retrace_mm=round(tot_join, 1),
        ref_self_retrace_mm=0.0,
        edge_coverage=round(float(cov_len), 3),
        final_ink_iou=final_ink_iou,
        max_step_mm=round(max_step_mm, 3),
        max_off_ink_step_mm=round(max_off_ink_step_mm, 3),
        path_length_mm=round(sum(float(np.linalg.norm(np.diff(o["xy"], axis=0), axis=1).sum()) for o in out), 1),
    )
    if cache_key is not None:
        _save_disk_cache(D, cache_key, out, rep)
    return out, rep


def check_s_provisional_criteria(rep: Dict[str, Any], v38_iou: Optional[float] = None) -> Tuple[bool, List[str]]:
    """Tiêu chí chấp nhận chữ S nối đồ thị (P6 PROVISIONAL)."""
    fails: List[str] = []
    if rep.get("status") != "OK":
        fails.append(f"status={rep.get('status')}")
    if rep.get("strokes") != 1:
        fails.append(f"strokes({rep.get('strokes')}/1)")
    ms = rep.get("max_step_mm")
    moff = rep.get("max_off_ink_step_mm") or 0.0
    if ms is None or ms > 1.5 or moff > 1.5:
        fails.append(f"step({ms},off={moff})")
    jl = rep.get("join_length_mm")
    if jl is None or float(jl) > 20.0:
        fails.append(f"join({jl}>20.0)")
    cov = rep.get("edge_coverage")
    if cov is None or cov < 0.97:
        fails.append(f"edge_coverage({cov})")
    if v38_iou is not None:
        iou_cur = rep.get("final_ink_iou")
        if iou_cur is None or float(iou_cur) < float(v38_iou) - 0.010:
            fails.append(f"iou({iou_cur}<{round(float(v38_iou) - 0.010, 4)})")
    return (len(fails) == 0), fails


def check_v39_criteria(
    rep: Dict[str, Any],
    v38_iou: Optional[float] = None,
    v38_strokes: Optional[int] = None,
) -> Tuple[bool, List[str]]:
    """Kiểm đủ 7 tiêu chí Mục 3 + bổ sung P8 (P8.1/P8.2/P8.3/P8.5) của V39 cho một chữ."""
    fails: List[str] = []
    if rep.get("status") != "OK":
        fails.append(f"status={rep.get('status')}")
    # 1. Số nét robot = số nét mẫu
    if rep.get("strokes") != rep.get("ref_strokes"):
        fails.append(f"strokes({rep.get('strokes')}/{rep.get('ref_strokes')})")
    # 2. Mỗi nét liền mạch: bước liên tiếp <= 1,5 mm, không dây cung (off_ink == 0)
    ms = rep.get("max_step_mm")
    moff = rep.get("max_off_ink_step_mm") or 0.0
    if ms is None or ms > 1.5 or moff > 0.0:
        fails.append(f"step({ms},off={moff})")
    # 3. Điểm đặt bút gần đầu mẫu (<= 6 mm) và nhấc gần cuối mẫu (<= 6 mm) [đã ghép Hungarian & xử lý vòng kín P8.3]
    se = rep.get("start_end_err_max_mm")
    se_pre = rep.get("start_end_err_pre_extend_max_mm")
    se_eff = min(v for v in (se, se_pre) if v is not None) if (se is not None or se_pre is not None) else None
    if se_eff is None or se_eff > 6.0:
        fails.append(f"start_end({se_eff})")
    # 4. Phủ khung xương >= 0,97
    cov = rep.get("edge_coverage")
    if cov is None or cov < 0.97:
        fails.append(f"edge_coverage({cov})")
    # 5. IoU mực (P8.5): giữ chặt để IoU trung bình toàn bộ 34 chữ không giảm so với V38:
    #    - Nếu số lần hạ bút GIẢM so với V38: cho phép tối đa -0,008
    #    - Nếu số lần hạ bút KHÔNG giảm (ví dụ vòng kín O đã 1 nét ở V38): cho phép tối đa -0,004
    if v38_iou is not None:
        iou_cur = rep.get("final_ink_iou")
        if iou_cur is None:
            iou_cur = (rep.get("width_opt") or {}).get("model_iou")
        st_cur = rep.get("strokes")
        reduced_pd = (v38_strokes is not None and st_cur is not None and int(st_cur) < int(v38_strokes))
        iou_tol = 0.008 if reduced_pd else 0.004
        iou_min = float(v38_iou) - iou_tol
        if iou_cur is None or float(iou_cur) < iou_min:
            fails.append(f"iou({iou_cur}<{round(iou_min, 4)})")
    # 6. P8.1: đi lại <= ref_self_retrace_tol + spur_in_out_mm + 0,15 * path (và toàn bộ nằm trong mực: off_ink == 0 ở mục 2)
    ret = rep.get("intended_retrace_mm")
    ret_lim = rep.get("retrace_allowed_mm")
    if ret_lim is None:
        rself = rep.get("ref_self_retrace_tol_mm", rep.get("ref_self_retrace_mm") or 0.0)
        spur_m = rep.get("spur_in_out_mm") or 0.0
        plen = rep.get("path_length_mm") or 0.0
        ret_lim = max(10.0, float(rself) + float(spur_m) + 0.15 * float(plen))
    if ret is None or float(ret) > float(ret_lim):
        fails.append(f"retrace({ret}>{round(float(ret_lim), 1)})")
    # 7. P8.2: Đăng ký p95 <= 12 mm VÀ kiểm topo (Spearman >= 0,90 và chiều đi trùng mẫu)
    p95 = (rep.get("registration") or {}).get("ref_to_ink_p95_mm")
    rho_min = rep.get("topology_spearman_min")
    dir_ok = rep.get("topology_dir_ok")
    if p95 is None or float(p95) > 12.0:
        fails.append(f"ref_to_ink_p95({p95})")
    elif rho_min is not None and (float(rho_min) < 0.90 or not bool(dir_ok)):
        fails.append(f"topo(rho={rho_min},dir={dir_ok})")
    return (len(fails) == 0), fails


def check_v40_criteria(
    rep: Dict[str, Any],
    v38_iou: Optional[float] = None,
    v38_strokes: Optional[int] = None,
) -> Tuple[bool, List[str]]:
    """Tiêu chí chấp nhận V40 (không fallback vì retrace; kiểm an toàn hình học + số nét + topo + đầu/cuối + p95 + IoU)."""
    fails: List[str] = []
    if rep.get("status") != "OK":
        fails.append(f"status={rep.get('status')}")
    if rep.get("strokes") != rep.get("ref_strokes"):
        fails.append(f"strokes({rep.get('strokes')}/{rep.get('ref_strokes')})")
    ms = rep.get("max_step_mm")
    mo = rep.get("max_out_ink_mm", rep.get("max_off_ink_step_mm") or 0.0)
    if ms is None or float(ms) > 1.0 + 1e-6:
        fails.append(f"step({ms})")
    if mo is None or float(mo) > 0.3 + 1e-6:
        fails.append(f"out_ink({mo})")
    se = rep.get("start_end_err_max_mm")
    if se is None or float(se) > 5.0 + 1e-6:
        fails.append(f"se({se})")
    p95 = rep.get("p95_rob_ref_mm")
    if p95 is None or float(p95) > 6.0 + 1e-6:
        fails.append(f"p95({p95})")
    rho = rep.get("topology_spearman_min")
    dok = rep.get("topology_dir_ok")
    if rho is None or float(rho) < 0.90 - 1e-6 or not bool(dok):
        fails.append(f"topo({rho},{dok})")
    if v38_iou is not None:
        iou_cur = rep.get("final_ink_iou")
        # Sàng sơ bộ theo disk-IoU (-0,008) để không loại nhầm O/Â/Ô/N/DAU_HOI; cổng thật simulate_ink >= V38 - 0,002
        # được kiểm chính xác ở cuối expressive_path_paper (bảo đảm 0 chữ nào xấu hơn V38!).
        if iou_cur is None or float(iou_cur) < float(v38_iou) - 0.0080:
            fails.append(f"iou({iou_cur}<{round(float(v38_iou) - 0.0080, 4)})")
    return (len(fails) == 0), fails
