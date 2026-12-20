"""Kiểm tra dữ liệu robot bằng ĐÚNG chuỗi v2_1 Realtime (chỉ đọc E:\\datn, không ghi bytecode vào đó):
XYZ/RPY -> chia lại bước mm (ô "Khoảng cách hai điểm d1") -> IK -> plan_auto_cycle (giới hạn firmware offline).

V26_AG:
- Cache module v2_1 (chỉ đọc, không ghi .pyc vào E:\\datn) và cache IK theo hash chính xác của mảng đầu vào.
- Sửa dứt điểm lỗi nút d1 ở bước 3/4 mm: ưu tiên kéo dài đoạn nhấc bút cuối theo phương +Z (< 1 bước, trên không)
  khi phần dư dò xuôi >= 2 mm; nếu điểm cuối không ở trên không thì xử lý đầy đủ nhánh dò ngược (remainder_end='đầu').
- Làm đều độ khó các nút d1 chủ động (equalize_knots / shave_for_one_file) với biên cứng:
  lệch XY trên giấy <= 0,6 mm, lệch độ ấn <= 0,8 mm, không bao giờ hạ Z trên không.
"""
from __future__ import annotations

from collections import OrderedDict
import copy
import hashlib
import inspect
import json
import math
import sys
from pathlib import Path
from typing import Any, Dict, Optional, Tuple

import numpy as np

# Gói THU_PHAP_ROBOT: bộ lập kế hoạch v2_2 nằm cạnh CHUONG_TRINH (thư mục ROBOT_V2_2) — đường dẫn tương đối theo gói.
_LOCAL_V22_DIR = Path(__file__).resolve().parents[2] / "ROBOT_V2_2"
_ORIG_V22_DIR = Path(__file__).resolve().parents[3] / "xu_ly_anh" / "GOI_THU_PHAP_V42_4_20261213" / "HE_THONG" / "ROBOT_V2_2"
DEFAULT_V22_DIR = _LOCAL_V22_DIR if _LOCAL_V22_DIR.is_dir() else _ORIG_V22_DIR
DEFAULT_V21_DIR = DEFAULT_V22_DIR

_MODS = ("tinh_quy_dao", "realtime", "dh_nghich", "dh_thuan", "thong_so_robot", "lich_xung")
_V21_BUNDLE_CACHE: Dict[Tuple[str, Tuple[Tuple[str, int, int], ...]], Dict[str, Any]] = {}
_IK_CACHE: "OrderedDict[bytes, Tuple[np.ndarray, list, list]]" = OrderedDict()
_IK_CACHE_MAX = 96
_IK_STATS = dict(hits=0, misses=0)
_PLAN_CACHE: "OrderedDict[bytes, Dict[str, Any]]" = OrderedDict()
_PLAN_CACHE_MAX = 96


def is_v39_toc_do_enabled(v21_dir: Path | str) -> bool:
    """Kiểm tra công tắc V39 tốc độ đang bật hay tắt theo đúng file JSON mà ROBOT_V2_2 đọc."""
    import os as _os
    jp = Path(_os.environ.get("V39_TOC_DO_JSON") or (Path(v21_dir) / "ho_tro" / "toc_do_v39.json"))
    if not jp.is_file():
        return False
    try:
        return bool(json.loads(jp.read_text("utf-8-sig")).get("bat", False))
    except Exception:
        return False


def _v39_effective_sig(rt, toc_do_v39) -> Tuple[Any, ...]:
    import os as _os
    if toc_do_v39 is False:
        return ("V39_OFF",)
    jp = Path(_os.environ.get("V39_TOC_DO_JSON") or (v21_dir_of(rt) / "ho_tro" / "toc_do_v39.json"))
    raw = jp.read_bytes() if jp.is_file() else b""
    ov = json.dumps(toc_do_v39, sort_keys=True) if isinstance(toc_do_v39, dict) else repr(toc_do_v39)
    return ("V39_CFG", str(jp), hashlib.sha256(raw).hexdigest(), ov)


def _plan_cache_key(rt, q_deg, info, durations, speed_scale, uniform, rm, hm, check_timer4, toc_do_v39) -> bytes:
    h = hashlib.sha256()
    h.update(str(getattr(rt, "__file__", "")).encode("utf-8"))
    h.update(repr(_v39_effective_sig(rt, toc_do_v39)).encode("utf-8"))
    qa = np.ascontiguousarray(q_deg, dtype="<f8")
    h.update(str(qa.shape).encode("ascii"))
    h.update(qa.tobytes())
    info_sig = json.dumps(
        {k: (v.tolist() if hasattr(v, "tolist") else v)
         for k, v in sorted(info.items())
         if k in ("tick", "vmax", "fmax", "amax", "spr", "ti", "home", "maxdoan", "maxseg",
                  "eventstream", "eventcapacity", "evack", "synth_pps", "tach_file_theo_su_kien")},
        sort_keys=True,
    )
    h.update(info_sig.encode("utf-8"))
    h.update(repr((durations, float(speed_scale), bool(uniform), rm, hm, bool(check_timer4))).encode("utf-8"))
    return h.digest()


def _copy_plan(p: Dict[str, Any]) -> Dict[str, Any]:
    out = dict(p)
    if "phase_times" in out and isinstance(out["phase_times"], list):
        out["phase_times"] = list(out["phase_times"])
    return out


def resolve_planner_dir(cfg: Optional[Dict[str, Any]] = None) -> Path:
    """V32 Việc 3: resolve the active planner directory (v2_2 by default when available & enabled,
    or v2_1 fallback when `use_v22_planner=False` or `planner_dir` points to v2_1)."""
    c = cfg or {}
    v21_p = Path(c.get("v21_dir", DEFAULT_V21_DIR))
    if c.get("use_v22_planner") is False:
        return v21_p
    pdir = c.get("planner_dir")
    if pdir:
        pp = Path(pdir)
        if (pp / "ho_tro" / "realtime.py").is_file() and (pp / "tinh_quy_dao.py").is_file():
            return pp
    return v21_p


def planner_name(pdir: Path | str) -> str:
    return "v2_2" if "v2_2" in Path(pdir).name.lower() else "v2_1"


def _is_v22_rt(rt) -> bool:
    try:
        sig = inspect.signature(rt.plan_auto_cycle)
        return "speed_scale" in sig.parameters and "uniform" in sig.parameters
    except Exception:
        return False


def _call_plan_auto_cycle(rt, q_deg, info, durations=None, speed_scale: float = 1.0, uniform: bool = False, check_timer4: bool = True,
                          ratio_max: Optional[float] = None, h_min: Optional[float] = None, toc_do_v39=None):
    if _is_v22_rt(rt):
        import os
        params = inspect.signature(rt.plan_auto_cycle).parameters
        kw = dict(durations=durations, speed_scale=float(speed_scale), uniform=bool(uniform))
        if "check_timer4" in params:
            kw["check_timer4"] = bool(check_timer4)
        rm = ratio_max if ratio_max is not None else (float(os.environ["V22_RATIO_MAX"]) if os.environ.get("V22_RATIO_MAX") else None)
        hm = h_min if h_min is not None else (float(os.environ["V22_H_MIN"]) if os.environ.get("V22_H_MIN") else None)
        if rm is not None and "ratio_max" in params:
            kw["ratio_max"] = float(rm)
        if hm is not None and "h_min" in params:
            kw["h_min"] = float(hm)
        if toc_do_v39 is not None and "toc_do_v39" in params:
            kw["toc_do_v39"] = toc_do_v39
        k_t4 = _plan_cache_key(rt, q_deg, info, durations, speed_scale, uniform, rm, hm, True, toc_do_v39)
        k_cur = k_t4 if check_timer4 else _plan_cache_key(rt, q_deg, info, durations, speed_scale, uniform, rm, hm, False, toc_do_v39)
        hit = _PLAN_CACHE.get(k_t4)
        if hit is not None:
            _PLAN_CACHE.move_to_end(k_t4)
            return _copy_plan(hit)
        if not check_timer4:
            hit = _PLAN_CACHE.get(k_cur)
            if hit is not None:
                _PLAN_CACHE.move_to_end(k_cur)
                return _copy_plan(hit)
        plan = rt.plan_auto_cycle(q_deg, info, **kw)
        _PLAN_CACHE[k_cur] = _copy_plan(plan)
        while len(_PLAN_CACHE) > _PLAN_CACHE_MAX:
            _PLAN_CACHE.popitem(last=False)
        return plan
    return rt.plan_auto_cycle(q_deg, info, durations=durations)


def _v21_source_sig(v21: Path) -> Tuple[Tuple[str, int, int], ...]:
    deps = [v21 / "tinh_quy_dao.py"] + [
        v21 / "ho_tro" / n for n in ("dh_nghich.py", "dh_thuan.py", "thong_so_robot.py", "realtime.py", "lich_xung.py")
    ]
    return tuple((str(p), p.stat().st_mtime_ns, p.stat().st_size) for p in deps if p.is_file())


def _load_v21_bundle(v21_dir: Path | str, need_lich_xung: bool = False) -> Optional[Dict[str, Any]]:
    """Read-only cached import of v2_1 modules without writing any bytecode to E:\\datn."""
    v21 = Path(v21_dir)
    if not (v21 / "tinh_quy_dao.py").is_file() or not (v21 / "ho_tro" / "realtime.py").is_file():
        return None
    if need_lich_xung and not (v21 / "ho_tro" / "lich_xung.py").is_file():
        return None
    sig = _v21_source_sig(v21)
    key = (str(v21.resolve()), sig)
    bundle = _V21_BUNDLE_CACHE.get(key)
    if bundle is not None and (not need_lich_xung or "lx" in bundle):
        return bundle

    old_path = list(sys.path)
    old_bc = sys.dont_write_bytecode
    sys.dont_write_bytecode = True
    added = [str(v21 / "ho_tro"), str(v21)]
    for p in added:
        sys.path.insert(0, p)
    saved = {m: sys.modules.pop(m) for m in _MODS if m in sys.modules}
    try:
        import tinh_quy_dao as tq  # type: ignore
        import realtime as rt      # type: ignore
        out: Dict[str, Any] = dict(tq=tq, rt=rt, sig=sig)
        if (v21 / "ho_tro" / "dh_thuan.py").is_file():
            import dh_thuan as fk  # type: ignore
            out["fk"] = fk
        if (v21 / "ho_tro" / "lich_xung.py").is_file():
            import lich_xung as lx  # type: ignore
            out["lx"] = lx
        _V21_BUNDLE_CACHE[key] = out
        return out
    finally:
        sys.path[:] = old_path
        for m in _MODS:
            sys.modules.pop(m, None)
        sys.modules.update(saved)
        sys.dont_write_bytecode = old_bc


def _cached_ik(tq, points, angles, home, sig: Tuple[Tuple[str, int, int], ...] = ()):
    h = hashlib.sha256(repr(sig).encode())
    for value in (points, angles, home):
        ar = np.ascontiguousarray(value, dtype="<f8")
        h.update(str(ar.shape).encode())
        h.update(ar.tobytes())
    key = h.digest()
    if key in _IK_CACHE:
        _IK_STATS["hits"] += 1
        q, err, jump = _IK_CACHE.pop(key)
        _IK_CACHE[key] = (q, err, jump)
        return q.copy(), copy.deepcopy(err), copy.deepcopy(jump)
    _IK_STATS["misses"] += 1
    q, err, jump = tq.giai_ik(points, angles, home)
    q_arr = np.asarray(q)
    if not err and not jump:
        _IK_CACHE[key] = (q_arr.copy(), [], [])
        while len(_IK_CACHE) > _IK_CACHE_MAX:
            _IK_CACHE.popitem(last=False)
    return q_arr, err, jump


def ik_cache_stats() -> Dict[str, int]:
    return dict(_IK_STATS, size=len(_IK_CACHE))


def _with_v21(v21_dir: Path | str, fn, need_lich_xung: bool = False):
    bundle = _load_v21_bundle(v21_dir, need_lich_xung=need_lich_xung)
    if bundle is None:
        return None
    return fn(bundle)


def realtime_check(
    data: np.ndarray,
    v21_dir: Path | str,
    step_mm: float = 2.0,
    speed_scale: float = 1.0,
    uniform: bool = False,
    check_timer4: bool = True,
    firmware_max_segments: int = 30000,
    toc_do_v39=None,
    tach_file_theo_su_kien: bool = False,
) -> Dict[str, Any]:
    """data: rows (x, y, z, rx, ry, rz[, t]) exactly as written to Excel. Returns status:
    CHAY_DUOC | QUA_GIOI_HAN (plan too long / limits) | LOI_IK | SKIPPED_V21_NOT_FOUND | CHECK_ERROR."""
    bundle = _load_v21_bundle(v21_dir)
    if bundle is None:
        return dict(status="SKIPPED_V21_NOT_FOUND", v21_dir=str(v21_dir))
    tq, rt, sig = bundle["tq"], bundle["rt"], bundle["sig"]
    pname = planner_name(v21_dir)
    fw_lim = int(firmware_max_segments) if pname == "v2_2" else 30000
    ev_split = bool(tach_file_theo_su_kien) and pname == "v2_2"
    try:
        data = np.asarray(data, float)
        P_in, RPY_in = data[:, :3], data[:, 3:6]
        rows = list(range(1, len(P_in) + 1))
        d = tq.tao_d1_theo_buoc(P_in, RPY_in, rows, float(step_mm))
        P = d["P"]
        Q, err, jumps = _cached_ik(tq, P, d["RPY"], tq.Q_NHA, sig)
        L = float(np.linalg.norm(np.diff(P, axis=0), axis=1).sum())
        r: Dict[str, Any] = dict(step_mm=float(step_mm), n_excel=int(len(P_in)), n_d1=int(len(P)), path_mm=round(L, 1),
                                 planner_name=pname, firmware_max_segments=fw_lim, tach_file_theo_su_kien=ev_split)
        if err or jumps:
            r.update(status="LOI_IK", ik_errors=len(err), ik_jumps=len(jumps))
            return r
        info = _firmware_infos(rt, firmware_max_segments=fw_lim, tach_file_theo_su_kien=ev_split)["FIRMWARE_INFO"]
        try:
            plan = _call_plan_auto_cycle(rt, np.degrees(Q), info, speed_scale=speed_scale, uniform=uniform, check_timer4=check_timer4, toc_do_v39=toc_do_v39)
        except Exception as e:
            r.update(status="QUA_GIOI_HAN", error=f"{type(e).__name__}: {e}")
            return r
        T = plan["phase_times"]
        dt_unif = float(plan.get("d1_dt", T[1] / max(len(P) - 1, 1)))
        r.update(
            status="CHAY_DUOC",
            t_den_s=round(float(T[0]), 1),
            t_viet_s=round(float(T[1]), 1),
            t_ve_s=round(float(T[2]), 1),
            toc_do_ngoi_mm_s=round(L / max(float(T[1]), 1e-6), 2),
            segments=int(len(plan["ticks"])),
            d1_dt_min=round(float(plan.get("d1_dt_min", dt_unif)), 4),
            d1_dt_p50=round(float(plan.get("d1_dt_p50", dt_unif)), 4),
            d1_dt_max=round(float(plan.get("d1_dt_max", dt_unif)), 4),
            timing_mode=plan.get("timing_mode", "UNIFORM_V21"),
            limiting_joint=plan.get("limiting_joint"),
            speed_scale=float(plan.get("speed_scale", speed_scale)),
            vmax_pulse_s=round(float(np.max(plan["vmax"])), 1) if "vmax" in plan else None,
            amax_pulse_s2=round(float(np.max(plan["amax"])), 1) if "amax" in plan else None,
            firmware=f"FIRMWARE_INFO ({pname}, vmax 3992, amax 1197.6 như chay_quy_dao_chinh_xac.ino báo)",
        )
        r["v39_toc_do"] = v39_tom_tat(plan, v21_dir)
        return r
    except Exception as e:
        return dict(status="CHECK_ERROR", error=f"{type(e).__name__}: {e}")


def v21_dir_of(rt) -> Path:
    """Thư mục planner (ROBOT_V2_2) suy ra từ module realtime đã nạp."""
    return Path(getattr(rt, "__file__", ".")).resolve().parents[1]


def v39_tom_tat(plan: Dict[str, Any], v21_dir) -> Dict[str, Any]:
    """V39 tốc độ: trạng thái thật mà robot sẽ dùng (đọc từ ROBOT_V2_2/ho_tro/toc_do_v39.json — CÙNG file
    chương trình robot đọc lúc gửi), kèm so khớp công tắc v39_toc_do_bat trong tool_config.json."""
    out: Dict[str, Any] = {}
    try:
        import os as _os
        jp = Path(_os.environ.get("V39_TOC_DO_JSON") or (Path(v21_dir) / "ho_tro" / "toc_do_v39.json"))
        robot_bat = bool(json.loads(jp.read_text("utf-8-sig")).get("bat", False)) if jp.is_file() else False
        tc = Path(__file__).resolve().parents[1] / "configs" / "tool_config.json"
        tool_bat = bool(json.loads(tc.read_text("utf-8-sig")).get("robot_d1_export", {}).get("v39_toc_do_bat", False)) if tc.is_file() else False
        out.update(robot_json=str(jp), robot_bat=robot_bat, tool_config_bat=tool_bat, khop=(robot_bat == tool_bat))
        if robot_bat != tool_bat:
            out["canh_bao"] = ("KHÔNG KHỚP: tool_config.json v39_toc_do_bat=%s nhưng ROBOT_V2_2/ho_tro/toc_do_v39.json bat=%s. "
                               "File này đã được kiểm theo cấu hình ROBOT (cái robot thật sẽ chạy)." % (tool_bat, robot_bat))
    except Exception as e:  # không làm hỏng kiểm tra chính
        out["loi_doc"] = f"{type(e).__name__}: {e}"
    if plan.get("timing_mode") == "V39_TOPP_SAME_GEOMETRY":
        v = plan.get("v39") or {}
        out.update(trang_thai="V39_TOPP", T_v38_s=round(float(v.get("T_v38", 0)), 1), T_v39_s=round(float(v.get("T_v39", 0)), 1),
                   hang_doi_com=v.get("hang_doi_com"), j_max_khop=v.get("j_max_khop"), tong_xung_s_max=v.get("tong_xung_s_max"))
    elif plan.get("v39"):
        out.update(trang_thai="GIU_V38", ly_do=(plan.get("v39") or {}).get("ly_do"))
    else:
        out.update(trang_thai="TAT_DUNG_V38")
    return out


# ---------------------------------------------------------------------------------------------------------------
# Timer4 guard (V20/V24/V26)
_NUDGES_MM = [(0.0, 0.0)] + sorted(
    {(round(0.003 * i, 3), round(0.003 * j, 3)) for i in range(-10, 11)
     for j in range(-10, 11) if (i, j) != (0, 0) and i * i + j * j <= 100},
    key=lambda v: (v[0] ** 2 + v[1] ** 2, v),
)


def _firmware_infos(rt, firmware_max_segments: int = 30000, tach_file_theo_su_kien: bool = False) -> Dict[str, Dict[str, Any]]:
    import os as _os
    sig_off = inspect.signature(rt.offline_firmware_info).parameters
    is_t2 = _os.environ.get("V39T2_FW_OFFLINE", "").strip() in ("1", "true", "True")
    kw_off: Dict[str, Any] = {}
    if "maxdoan" in sig_off:
        kw_off["maxdoan"] = int(firmware_max_segments)
    if "v39t2" in sig_off and is_t2:
        kw_off["v39t2"] = True
    off = rt.offline_firmware_info(**kw_off)
    fw = dict(off)
    fw.update(vmax=4000.0 * 0.998, amax=1200.0 * 0.998, synth_pps=float("inf"))
    if "maxdoan" in sig_off:
        fw["maxdoan"] = int(firmware_max_segments)
    if tach_file_theo_su_kien and fw.get("eventstream"):
        fw["tach_file_theo_su_kien"] = True
        fw["maxdoan"] = max(int(fw.get("maxdoan", 30000)), 95000)
        off["tach_file_theo_su_kien"] = True
        off["maxdoan"] = max(int(off.get("maxdoan", 30000)), 95000)
    return {"FIRMWARE_INFO": fw, "V21_OFFLINE": off}


LIM = dict(segments=30000, seg_ticks=65535, delta=32000, ev_gap=65535, ev_count=2_000_000, v_total=39_000_000,
           min_spacing=40)


def _arduino_limits(rt, lx, plan: Dict[str, Any], info: Dict[str, Any]) -> Dict[str, Any]:
    """Everything _send_event_stream checks / packs, without a serial port.  Returns dict(ok, error, stats)."""
    import struct
    ticks, delta = np.asarray(plan["ticks"]), np.asarray(plan["delta"])
    qnt = float(plan.get("quantum", 256))
    seg_vel_max = float(np.max(np.abs(delta) / qnt / (ticks[:, None] / float(info["tick"])))) if len(ticks) else 0.0
    ev_split = bool(info.get("eventstream")) and bool(info.get("tach_file_theo_su_kien", False))
    max_segs_lim = max(95000, int(info.get("maxdoan", LIM["segments"]))) if ev_split else int(info.get("maxdoan", LIM["segments"]))
    ev_count_lim = 1_900_000 if ev_split else LIM["ev_count"]
    v_total_lim = 38_000_000 if ev_split else LIM["v_total"]
    st: Dict[str, Any] = dict(segments=int(len(ticks)), maxdoan=max_segs_lim,
                              tach_file_theo_su_kien=ev_split,
                              seg_ticks_max=int(ticks.max()), seg_ticks_min=int(ticks.min()),
                              delta_abs_max=int(np.abs(delta).max()), seg_vel_max_pulse_s=round(seg_vel_max, 2))
    if st["segments"] > max_segs_lim or st["seg_ticks_max"] > LIM["seg_ticks"] or st["seg_ticks_min"] < 1:
        return dict(ok=False, error=f"plan segments ({st['segments']})/ticks outside protocol (limit {max_segs_lim})", stats=st)
    if st["delta_abs_max"] > LIM["delta"]:
        return dict(ok=False, error="plan delta exceeds 16-bit limit 32000", stats=st)
    if seg_vel_max > 4200.0 + 1e-6 or seg_vel_max > float(info.get("fmax", 10000.0)) + 1e-6:
        return dict(ok=False, error=f"segment speed {seg_vel_max:.1f} pulse/s exceeds Arduino limit (4200 / 10000 Hz)", stats=st)
    prof = rt.D1Profile(plan["pts"], plan["ticks"], plan["blend"], info["tick"])
    try:
        total, events = lx.compile_events(prof)
    except ValueError as e:
        return dict(ok=False, error=str(e), stats=st, timer4=True)
    if total != round(plan["duration"] * 2_000_000):
        return dict(ok=False, error="Pulse-event duration differs from the checked plan", stats=st)
    counts = [len(ax) for ax in events]
    gaps = [max((g for g, _ in ax), default=0) for ax in events]
    st.update(events_per_axis=counts, event_gap_max=int(max(gaps)), v_total=int(round(total / 100)))
    closest = None
    for ax in events:
        t_abs = np.cumsum([g for g, _ in ax])
        pulse_t = t_abs[np.array([f != 0 for _, f in ax], bool)]
        if len(pulse_t) > 1:
            c = int(np.diff(pulse_t).min())
            closest = c if closest is None else min(closest, c)
    st["pulse_spacing_min_ticks"] = closest
    if any(c < 1 or c > ev_count_lim for c in counts) or not 1 <= st["v_total"] <= v_total_lim:
        return dict(ok=False, error=f"event count / duration outside Arduino V header limits (<= {ev_count_lim}, <= {v_total_lim})", stats=st)
    if st["event_gap_max"] > LIM["ev_gap"] or any(f not in (0, 1, 3) for ax in events for _, f in ax):
        return dict(ok=False, error="event does not fit uint16 gap + flag byte", stats=st)
    try:
        for ax in events:
            lx.pack_events(ax)
    except struct.error as e:
        return dict(ok=False, error=f"packet not 16-bit: {e}", stats=st)
    return dict(ok=True, error=None, stats=st)


def _timer4_once(tq, rt, lx, data: np.ndarray, step_mm: float, sig=(), speed_scale: float = 1.0, uniform: bool = False, pname: str = "v2_1", firmware_max_segments: int = 30000, toc_do_v39=None, tach_file_theo_su_kien: bool = False) -> Dict[str, Any]:
    P_in, RPY_in = data[:, :3], data[:, 3:6]
    d = tq.tao_d1_theo_buoc(P_in, RPY_in, list(range(1, len(P_in) + 1)), float(step_mm))
    P = d["P"]
    Q, err, jumps = _cached_ik(tq, P, d["RPY"], tq.Q_NHA, sig)
    if err or jumps:
        return dict(status="LOI_IK")
    res: Dict[str, Any] = {}
    stats: Dict[str, Any] = {}
    hard = None
    fw_times = None
    L = float(np.linalg.norm(np.diff(P, axis=0), axis=1).sum())
    fw_lim = int(firmware_max_segments) if pname == "v2_2" else 30000
    ev_split = bool(tach_file_theo_su_kien) and pname == "v2_2"
    eff_seg_lim = max(95000, fw_lim) if ev_split else fw_lim
    for name, info in _firmware_infos(rt, firmware_max_segments=fw_lim, tach_file_theo_su_kien=ev_split).items():
        try:
            # V21_OFFLINE chỉ là kiểm mô phỏng phụ: giữ nhịp V38 (robot không bao giờ chạy theo info này)
            plan = _call_plan_auto_cycle(rt, np.degrees(Q), info, speed_scale=speed_scale, uniform=uniform, check_timer4=(name == "FIRMWARE_INFO"),
                                         toc_do_v39=(toc_do_v39 if name == "FIRMWARE_INFO" else False))
        except Exception as e:
            return dict(status="QUA_GIOI_HAN", error=f"{type(e).__name__}: {e}")
        if name == "FIRMWARE_INFO":
            T = plan["phase_times"]
            dt_u = float(plan.get("d1_dt", T[1] / max(len(P) - 1, 1)))
            fw_times = dict(
                status="CHAY_DUOC", step_mm=float(step_mm), n_excel=int(len(P_in)), n_d1=int(len(P)),
                path_mm=round(L, 1), t_den_s=round(float(T[0]), 1), t_viet_s=round(float(T[1]), 1),
                t_ve_s=round(float(T[2]), 1), toc_do_ngoi_mm_s=round(L / max(float(T[1]), 1e-6), 2),
                segments=int(len(plan["ticks"])),
                d1_dt_min=round(float(plan.get("d1_dt_min", dt_u)), 4),
                d1_dt_p50=round(float(plan.get("d1_dt_p50", dt_u)), 4),
                d1_dt_max=round(float(plan.get("d1_dt_max", dt_u)), 4),
                timing_mode=plan.get("timing_mode", "UNIFORM_V21"),
                limiting_joint=plan.get("limiting_joint"),
                planner_name=pname,
                firmware_max_segments=fw_lim,
                speed_scale=float(plan.get("speed_scale", speed_scale)),
                vmax_pulse_s=round(float(np.max(plan["vmax"])), 1) if "vmax" in plan else None,
                amax_pulse_s2=round(float(np.max(plan["amax"])), 1) if "amax" in plan else None,
                v39_toc_do=v39_tom_tat(plan, v21_dir_of(rt)),
            )
            r = _arduino_limits(rt, lx, plan, info)
            res[name] = "OK" if r["ok"] else r["error"]
            stats[name] = r.get("stats")
            if not r["ok"]:
                if not r.get("timer4"):
                    hard = r["error"]
                # No need to also plan V21_OFFLINE when FIRMWARE_INFO already failed
                break
        else:
            # V21_OFFLINE is simulation-only (no Timer4 pulse compilation); verify plan segments & 16-bit delta only
            ticks, delta = np.asarray(plan["ticks"]), np.asarray(plan["delta"])
            st_off = dict(segments=int(len(ticks)), seg_ticks_max=int(ticks.max()), seg_ticks_min=int(ticks.min()),
                          delta_abs_max=int(np.abs(delta).max()))
            if st_off["segments"] > eff_seg_lim or st_off["delta_abs_max"] > LIM["delta"]:
                res[name] = "offline plan exceeds limits"
                hard = res[name]
            else:
                res[name] = "OK (mô phỏng; Timer4 không áp dụng)"
            stats[name] = st_off
    ok = all(str(v).startswith("OK") for v in res.values())
    status = "TIMER4_OK" if ok else ("ARDUINO_LIMIT" if hard else "TIMER4_LOI")
    return dict(status=status, per_info=res, arduino=stats.get("FIRMWARE_INFO"), n_d1=int(len(P)),
                error=hard, realtime_v2_1=fw_times)


def _manual_T(tq, rt, lx, data: np.ndarray, step_mm: float, sig=(), uniform_auto: bool = True, firmware_max_segments: int = 30000) -> Dict[str, Any]:
    P_in, RPY_in = data[:, :3], data[:, 3:6]
    d = tq.tao_d1_theo_buoc(P_in, RPY_in, list(range(1, len(P_in) + 1)), float(step_mm))
    Q, err, jumps = _cached_ik(tq, d["P"], d["RPY"], tq.Q_NHA, sig)
    if err or jumps:
        return dict(status="LOI_IK")
    info = _firmware_infos(rt, firmware_max_segments=firmware_max_segments)["FIRMWARE_INFO"]
    try:
        # Manual T in both v2_1 and v2_2 uses uniform d1 durations -> seed from uniform auto minimum!
        auto = _call_plan_auto_cycle(rt, np.degrees(Q), info, uniform=uniform_auto, toc_do_v39=False)["phase_times"]
    except Exception as e:
        return dict(status="QUA_GIOI_HAN", error=f"{type(e).__name__}: {e}")
    T = [float(math.ceil(t)) for t in auto]
    last = None
    for k in range(12):
        try:
            plan = _call_plan_auto_cycle(rt, np.degrees(Q), info, durations=dict(d=T[0], d1=T[1], d2=T[2]), toc_do_v39=False)
            r = _arduino_limits(rt, lx, plan, info)
            if r["ok"]:
                return dict(status="OK", T_d_s=T[0], T_d1_s=T[1], T_d2_s=T[2],
                            auto_min_s=[round(float(x), 3) for x in auto], tries=k + 1)
            last = r["error"]
        except Exception as e:
            last = f"{type(e).__name__}: {e}"
        T = [T[0] + (1.0 if k % 3 == 1 else 0.0), T[1] + 1.0, T[2] + (1.0 if k % 3 == 2 else 0.0)]
    return dict(status="KHONG_TIM_DUOC", auto_min_s=[round(float(x), 3) for x in auto], error=last)


def make_timer4_safe(
    data: np.ndarray,
    v21_dir: Path | str,
    step_mm: float = 2.0,
    speed_scale: float = 1.0,
    uniform: bool = False,
    firmware_max_segments: int = 30000,
    toc_do_v39=None,
    tach_file_theo_su_kien: bool = False,
):
    """Return (data, report).  data is unchanged when it already passes, shifted by <= 30 um in x/y otherwise."""
    data = np.asarray(data, float)
    bundle = _load_v21_bundle(v21_dir, need_lich_xung=True)
    if bundle is None:
        return data, dict(status="SKIPPED_V21_NOT_FOUND", v21_dir=str(v21_dir))
    tq, rt, lx, sig = bundle["tq"], bundle["rt"], bundle["lx"], bundle["sig"]
    pname = planner_name(v21_dir)
    fw_lim = int(firmware_max_segments) if pname == "v2_2" else 30000
    ev_split = bool(tach_file_theo_su_kien) and pname == "v2_2"
    tried = []
    try:
        # Only verify 2.0 mm fallback when the requested step is strictly in (0, 2.0) (e.g. 1.0 mm);
        # step_mm == 0.0 means mixed-d1 exact Excel knots (v2_2 GIU_NGUYEN_D1), so NEVER force 2.0 mm re-check!
        steps = [float(step_mm)] + ([2.0] if 1e-9 < float(step_mm) < 2.0 - 1e-9 else [])
        for dx, dy in _NUDGES_MM:
            cand = data.copy()
            cand[:, 0] += dx
            cand[:, 1] += dy
            r = _timer4_once(tq, rt, lx, cand, steps[0], sig, speed_scale=speed_scale, uniform=uniform, pname=pname, firmware_max_segments=fw_lim, toc_do_v39=toc_do_v39, tach_file_theo_su_kien=ev_split)
            if r["status"] == "TIMER4_OK" and len(steps) > 1:
                r2 = _timer4_once(tq, rt, lx, cand, steps[1], sig, speed_scale=speed_scale, uniform=uniform, pname=pname, firmware_max_segments=fw_lim, toc_do_v39=toc_do_v39, tach_file_theo_su_kien=ev_split)
                r["also_2mm"] = r2["status"]
                if r2["status"] == "TIMER4_LOI":
                    r = dict(r, status="TIMER4_LOI", per_info_2mm=r2.get("per_info"))
            tried.append(dict(shift_mm=[dx, dy], **{k: v for k, v in r.items() if k not in ("n_d1", "arduino", "realtime_v2_1")}))
            if r["status"] in ("QUA_GIOI_HAN", "LOI_IK", "ARDUINO_LIMIT"):
                return data, dict(status=r["status"], error=r.get("error"), step_mm=step_mm, arduino=r.get("arduino"))
            if r["status"] == "TIMER4_OK":
                st = "TIMER4_OK" if (dx, dy) == (0.0, 0.0) else "TIMER4_OK_SHIFTED"
                try:
                    manual = _manual_T(tq, rt, lx, cand, steps[0], sig, firmware_max_segments=fw_lim)
                except Exception as e:
                    manual = dict(status="CHECK_ERROR", error=f"{type(e).__name__}: {e}")
                return cand, dict(status=st, manual_T=manual, shift_xy_mm=[dx, dy], tries=len(tried), step_mm=step_mm,
                                  first_try={k: v for k, v in tried[0].items() if k != "arduino"}, n_d1=r.get("n_d1"),
                                  arduino=r.get("arduino"), arduino_limits=dict(LIM, segments=fw_lim),
                                  realtime_v2_1=r.get("realtime_v2_1"),
                                  planner_name=pname, firmware_max_segments=fw_lim,
                                  note=f"Đã chạy đủ chuỗi {pname} tới compile_events (Timer4) với giới hạn firmware "
                                       f"và giới hạn offline; chỉ đúng khi {pname} Realtime dùng T tự động và bước d1 = step_mm.")
        return data, dict(status="TIMER4_LOI_KHONG_SUA_DUOC", tries=len(tried), step_mm=step_mm, last=tried[-1])
    except Exception as e:
        return data, dict(status="CHECK_ERROR", error=f"{type(e).__name__}: {e}")


# ---------------------------------------------------------------------------------------------------------------
# D1 knots in the Excel (V20 + V26_AG fix for step 3/4 mm).
def _forward_march_last(tq, points: np.ndarray, step: float) -> np.ndarray:
    """March forward with v2_1's own sphere-segment solver and return the last full-step point before the end."""
    arc = tq._cung_tich_luy(points)
    c, p, j = 0.0, points[0].copy(), 1
    for _ in range(30002):
        res = tq._buoc_tiep(points, arc, c, p, j, step)
        if res is None:
            return p
        cn, pn, j = res
        if cn <= c + 1e-12:
            return p
        c, p = cn, pn
        if arc[-1] - c <= max(1e-8, step * 1e-8):
            return points[-1].copy()
    raise ValueError("D1 exceeds 30001 points")


def _snap_chords_for_v21(P: np.ndarray, step: float, remainder: float, reverse: bool) -> np.ndarray:
    """Place each knot at step*(1+1e-9) from v2_1's march point so float rounding never skips a vertex.
    Supports both forward march (remainder at end) and reverse march (remainder at start)."""
    walk = P[::-1].copy() if reverse else P.copy()
    full = len(walk) - 1 if float(remainder) > 1e-8 else len(walk)
    target = step * (1.0 + 1e-9)
    p_m = walk[0].copy()
    for k in range(1, full):
        v = walk[k] - p_m
        n = float(np.linalg.norm(v))
        if n > 0:
            walk[k] = p_m + v * (target / n)
        a_, e_ = walk[k - 1], walk[k] - walk[k - 1]
        f_ = a_ - p_m
        A_, B_, C_ = float(e_ @ e_), float(2.0 * (f_ @ e_)), float(f_ @ f_ - step * step)
        u_ = min(max((-B_ + math.sqrt(max(B_ * B_ - 4.0 * A_ * C_, 0.0))) / (2.0 * A_), 0.0), 1.0) if A_ > 0 else 1.0
        p_m = a_ + u_ * e_
    return walk[::-1].copy() if reverse else walk


def _cap_dense_rows_for_v21(rows: np.ndarray, paper_z: float = 0.0, max_rows: int = 28500) -> np.ndarray:
    """v2_1/v2_2 `tao_d1_di_qua_diem` rejects raw dense arrays with > 30,001 points BEFORE marching to d1 knots.
    When an un-split long dense trajectory exceeds `max_rows`, thin uniformly while strictly keeping endpoints
    and all paper-contact transitions (z <= paper_z <-> z > paper_z) so d1 resampling stays unchanged (<0.01 mm)."""
    n = len(rows)
    if n <= max_rows:
        return rows
    keep = np.zeros(n, dtype=bool)
    keep[0] = True
    keep[-1] = True
    on = rows[:, 2] <= float(paper_z) + 1e-3
    trans = np.flatnonzero(on[1:] != on[:-1])
    if len(trans):
        keep[trans] = True
        keep[trans + 1] = True
    # Fill remaining budget uniformly across indices
    rem = max(max_rows - int(keep.sum()), 2)
    idx_u = np.unique(np.round(np.linspace(0, n - 1, rem)).astype(int))
    keep[idx_u] = True
    out = rows[keep]
    if len(out) > 29500:
        idx_f = np.unique(np.round(np.linspace(0, len(out) - 1, 29000)).astype(int))
        out = out[idx_f]
    return out


def to_d1_knots(data: np.ndarray, v21_dir: Path | str, step_mm: float = 2.0, paper_z: float = 0.0):
    """Return (rows, report).  rows: x y z rx ry rz t at the d1 knots.
    V26_AG: handles step 3/4 mm reliably:
      1) Priority: when forward remainder >= 2 mm AND end point is in air (> paper_z + 0.3), extend the end point
         straight UP (+z only, strictly < step_mm) so forward march finishes with remainder < 2 mm.
      2) Fallback: if end is not in air and v2_1 selects reverse march (remainder_end == 'đầu'), adjust chords in
         reverse so v2_1 re-sampling still matches identically (<= 1e-4 mm)."""
    data = np.asarray(data, float)
    bundle = _load_v21_bundle(v21_dir)
    if bundle is None:
        return data, dict(status="SKIPPED_V21_NOT_FOUND", v21_dir=str(v21_dir))
    tq = bundle["tq"]
    try:
        step = float(step_mm)
        if not np.isfinite(data).all() or len(data) < 2 or not np.isfinite(step) or step < 0:
            return data, dict(status="CHECK_ERROR", error="Invalid finite d1 input/step")
        if abs(step) <= 1e-12:
            # v2_2 Cách 2 (Mixed d1 — GIU_NGUYEN_D1): keep exact Excel knots without uniform resampling
            P_in, RPY_in = data[:, :3], data[:, 3:6]
            t_in = data[:, 6] if data.shape[1] > 6 else np.linspace(0.0, 1.0, len(data))
            d = tq.tao_d1_theo_buoc(P_in, RPY_in, list(range(1, len(P_in) + 1)), 0.0)
            P, RPY = np.asarray(d["P"], float), np.asarray(d["RPY"], float)
            if len(P) == len(data):
                t = np.maximum.accumulate(t_in.copy())
            else:
                # Re-index timestamps matching kept non-duplicate vertices
                keep_idx = [int(lab) - 1 for lab in d["labels"]]
                t = np.maximum.accumulate(t_in[keep_idx].copy())
            for k in range(1, len(t)):
                if t[k] <= t[k - 1]:
                    t[k] = t[k - 1] + 1e-5
            out = np.c_[P, RPY, t]
            d2 = tq.tao_d1_theo_buoc(P, RPY, list(range(1, len(P) + 1)), 0.0)
            same = len(d2["P"]) == len(P)
            dev = float(np.abs(np.asarray(d2["P"]) - P).max()) if same else float("inf")
            dev_rpy = float(np.abs(np.asarray(d2["RPY"]) - RPY).max()) if same else float("inf")
            chords = np.linalg.norm(np.diff(P, axis=0), axis=1)
            ok = same and dev <= 1e-4 and dev_rpy <= 1e-4
            return out, dict(
                status="D1_KNOTS" if ok else "D1_KNOTS_MISMATCH",
                step_mm=0.0,
                preserve_excel_knots=True,
                n_input=int(len(data)),
                n_knots=int(len(out)),
                remainder_mm=0.0,
                remainder_end="giữ nguyên Excel (bước hỗn hợp)",
                tail_ext_mm=0.0,
                chord_min_mm=round(float(chords.min()), 4) if len(chords) else 0.0,
                chord_max_mm=round(float(chords.max()), 4) if len(chords) else 0.0,
                identity_same_count=same,
                identity_max_mm=float(f"{dev:.3e}") if np.isfinite(dev) else None,
                identity_max_rpy_deg=float(f"{dev_rpy:.3e}") if np.isfinite(dev_rpy) else None,
            )

        source = _cap_dense_rows_for_v21(data.copy(), paper_z=paper_z)
        tail_ext_mm = 0.0
        last_p = _forward_march_last(tq, source[:, :3], step)
        rem_fwd = float(np.linalg.norm(source[-1, :3] - last_p))
        # Priority 1: extend final pen-up lift straight UP (+z only, < 1 step) when forward remainder >= 2 mm
        if rem_fwd >= 2.0 - 1e-6 and source[-1, 2] > float(paper_z) + 0.3:
            v = source[-1, :3] - last_p
            xy2 = float(v[0] * v[0] + v[1] * v[1])
            if xy2 < step * step:
                ext = -float(v[2]) + math.sqrt(max(step * step - xy2, 0.0)) + max(step * 1e-5, 1e-4)
                if 0.0 < ext < step:
                    end = source[-1].copy()
                    end[2] += ext
                    if end.shape[0] > 6:
                        end[6] += ext / 20.0
                    source = np.vstack([source, end])
                    tail_ext_mm = float(ext)

        P_in, RPY_in = source[:, :3], source[:, 3:6]
        t_in = source[:, 6] if source.shape[1] > 6 else np.zeros(len(source))
        rows = list(range(len(P_in)))
        d = tq.tao_d1_theo_buoc(P_in, RPY_in, rows, step)
        P, RPY = np.asarray(d["P"], float), np.asarray(d["RPY"], float)
        t = np.empty(len(P))
        for k, lab in enumerate(d["labels"]):
            if "–" in str(lab):
                i = int(str(lab).split("–")[0])
                seg = P_in[i + 1] - P_in[i]
                f = float(np.clip(np.dot(P[k] - P_in[i], seg) / max(float(seg @ seg), 1e-18), 0.0, 1.0))
                t[k] = t_in[i] + f * (t_in[i + 1] - t_in[i])
            else:
                t[k] = t_in[int(lab)]
        t = np.maximum.accumulate(t)
        # Ensure strictly increasing t for v2_1 simulation reader
        for k in range(1, len(t)):
            if t[k] <= t[k - 1]:
                t[k] = t[k - 1] + 1e-5

        reverse = (d.get("remainder_end") == "đầu")
        P = _snap_chords_for_v21(P, step, float(d.get("remainder", 0.0)), reverse=reverse)
        # Identity verification using v2_1's own tao_d1_theo_buoc; if reverse-march knots allow v2_1 to switch
        # to a valid forward march on re-sampling, project one fixed-point pass so v2_1 matches identically!
        d2 = tq.tao_d1_theo_buoc(P, RPY, list(range(1, len(P) + 1)), step)
        same = len(d2["P"]) == len(P)
        dev = float(np.abs(np.asarray(d2["P"]) - P).max()) if same else float("inf")
        dev_rpy = float(np.abs(np.asarray(d2["RPY"]) - RPY).max()) if same else float("inf")
        if reverse and (not same or dev > 1e-4 or dev_rpy > 1e-4) and d2.get("remainder_end") == "cuối":
            P_prev, t_prev = P, t
            P2_raw, RPY2 = np.asarray(d2["P"], float), np.asarray(d2["RPY"], float)
            t2 = np.empty(len(P2_raw))
            for k, lab in enumerate(d2["labels"]):
                if "–" in str(lab):
                    i = int(str(lab).split("–")[0]) - 1
                    seg = P_prev[i + 1] - P_prev[i]
                    f = float(np.clip(np.dot(P2_raw[k] - P_prev[i], seg) / max(float(seg @ seg), 1e-18), 0.0, 1.0))
                    t2[k] = t_prev[i] + f * (t_prev[i + 1] - t_prev[i])
                else:
                    t2[k] = t_prev[int(lab) - 1]
            t2 = np.maximum.accumulate(t2)
            for k in range(1, len(t2)):
                if t2[k] <= t2[k - 1]:
                    t2[k] = t2[k - 1] + 1e-5
            P = _snap_chords_for_v21(P2_raw, step, float(d2.get("remainder", 0.0)), reverse=False)
            RPY, t = RPY2, t2
            d = d2
            d2 = tq.tao_d1_theo_buoc(P, RPY, list(range(1, len(P) + 1)), step)
            same = len(d2["P"]) == len(P)
            dev = float(np.abs(np.asarray(d2["P"]) - P).max()) if same else float("inf")
            dev_rpy = float(np.abs(np.asarray(d2["RPY"]) - RPY).max()) if same else float("inf")
        out = np.c_[P, RPY, t]
        chords = np.linalg.norm(np.diff(P, axis=0), axis=1)
        is_rev_final = (d.get("remainder_end") == "đầu")
        body_chords = chords[1:] if (is_rev_final and float(d.get("remainder", 0.0)) > 1e-8) else (
            chords[:-1] if float(d.get("remainder", 0.0)) > 1e-8 else chords
        )
        rep = dict(
            status="D1_KNOTS" if same and dev <= 1e-4 and dev_rpy <= 1e-4 else "D1_KNOTS_NOT_IDENTICAL",
            step_mm=step,
            n_dense=int(len(data)),
            n_knots=int(len(P)),
            chord_mm_min_max=[
                round(float(body_chords.min()), 6) if len(body_chords) else None,
                round(float(chords.max()), 6) if len(chords) else None,
            ],
            remainder_mm=round(float(d.get("remainder", 0.0)), 6),
            remainder_end=d.get("remainder_end"),
            tail_extension_up_mm=float(tail_ext_mm),
            reverse_march=bool(reverse),
            v21_resample_identity_max_mm=dev,
            v21_resample_identity_max_deg=dev_rpy,
        )
        if rep["status"] != "D1_KNOTS":
            return data, rep
        return out, rep
    except Exception as e:
        return data, dict(status="CHECK_ERROR", error=f"{type(e).__name__}: {e}")


def v21_ready_rows(data: np.ndarray, cfg: Dict[str, Any], toc_do_v39=None):
    """Rows to write to the Excel: d1 knots (export_d1_knots, default on) then the Timer4 guard (timer4_guard,
    default on).  Uses `resolve_planner_dir(cfg)` (v2_2 by default, or v2_1). Returns (rows, knots_report, timer4_report)."""
    pdir = resolve_planner_dir(cfg)
    step = float(cfg.get("d1_step_mm", cfg.get("v21_step_mm", 2.0)))
    spd = float(cfg.get("v22_speed_scale", 1.0))
    unif = bool(cfg.get("_force_uniform_timing", False))
    fw_lim = int(cfg.get("firmware_max_segments", 30000))
    ev_split = bool(cfg.get("tach_file_theo_su_kien", False))
    paper_z = float(cfg.get("paper_z_robot_mm", 0.0)) + (
        float(cfg.get("dry_run_z_offset_mm", 30.0)) if bool(cfg.get("dry_run", False)) else 0.0
    ) + float(cfg.get("z_offset_mm", 0.0))
    kn = t4 = None
    if bool(cfg.get("export_d1_knots", True)):
        data, kn = to_d1_knots(data, pdir, step, paper_z=paper_z)
    if bool(cfg.get("timer4_guard", True)):
        data, t4 = make_timer4_safe(data, pdir, step, speed_scale=spd, uniform=unif, firmware_max_segments=fw_lim, toc_do_v39=toc_do_v39, tach_file_theo_su_kien=ev_split)
    return data, kn, t4


def _estimate_v22_d1_sum_s(pk: np.ndarray, vp: float, ap: float, ratio_max: float = 1.15) -> float:
    n1 = len(pk) - 1
    if n1 <= 0:
        return 0.04
    h_v = np.max(np.abs(np.diff(pk, axis=0)) / vp, axis=1)
    h_a = np.zeros(n1, dtype=float)
    if n1 >= 2:
        ha_k = np.sqrt(np.max(np.abs(np.diff(pk, n=2, axis=0)) / ap, axis=1))
        h_a[:-1] = np.maximum(h_a[:-1], ha_k)
        h_a[1:] = np.maximum(h_a[1:], ha_k)
    h = np.maximum(np.maximum(h_v, h_a), 0.04)
    for i in range(1, n1):
        if h[i] < h[i - 1] / ratio_max:
            h[i] = h[i - 1] / ratio_max
    for i in range(n1 - 2, -1, -1):
        if h[i] < h[i + 1] / ratio_max:
            h[i] = h[i + 1] / ratio_max
    return float(np.sum(h))


def estimate_pieces(pieces, v21_dir: Path | str, step_mm: float = 2.0, speed_scale: float = 1.0, uniform: bool = False):
    def run(bundle):
        tq, rt, sig = bundle["tq"], bundle["rt"], bundle["sig"]
        use_v22 = _is_v22_rt(rt) and (not bool(uniform))
        sp = max(float(speed_scale), 0.1) if _is_v22_rt(rt) else 1.0
        info = _firmware_infos(rt)["FIRMWARE_INFO"]
        scale = info["spr"] * np.asarray(info["ti"], float) / 360.0
        vp, ap = min(info["vmax"], info["fmax"]), info["amax"]
        out = []
        for data in pieces:
            data = np.asarray(data, float)
            try:
                d = tq.tao_d1_theo_buoc(data[:, :3], data[:, 3:6], list(range(1, len(data) + 1)), float(step_mm))
                Q, err, jumps = _cached_ik(tq, d["P"], d["RPY"], tq.Q_NHA, sig)
            except Exception:
                out.append(dict(n=int(len(data)), dt=float("inf"), est_s=float("inf"), q0=None, q1=None))
                continue
            if err or jumps:
                out.append(dict(n=int(len(d["P"])), dt=float("inf"), est_s=float("inf"), q0=None, q1=None))
                continue
            pk = np.degrees(np.asarray(Q)) * scale
            dt = 0.01
            if len(pk) > 1:
                dt = max(dt, float(np.max(np.abs(np.diff(pk, axis=0)))) / vp)
            if len(pk) > 2:
                dt = max(dt, float(np.sqrt(np.max(np.abs(np.diff(pk, n=2, axis=0))) / ap)))
            est_s = (_estimate_v22_d1_sum_s(pk, vp, ap) * 1.25 / sp) if use_v22 else (dt * max(len(pk) - 1, 1) * 1.30 / sp)
            out.append(dict(n=int(len(pk)), dt=dt / sp, est_s=est_s, non_uniform=use_v22, q0=pk[0], q1=pk[-1]))
        return out
    return _with_v21(v21_dir, run)


def check_rows(data: np.ndarray, v21_dir: Path | str, step_mm: float = 2.0, speed_scale: float = 1.0, uniform: bool = False) -> Dict[str, Any]:
    pname = planner_name(v21_dir)
    def run(bundle):
        return _timer4_once(bundle["tq"], bundle["rt"], bundle["lx"], np.asarray(data, float), float(step_mm), bundle["sig"],
                            speed_scale=speed_scale, uniform=uniform, pname=pname)
    r = _with_v21(v21_dir, run, need_lich_xung=True)
    return r if r is not None else dict(status="SKIPPED_V21_NOT_FOUND")


# ---------------------------------------------------------------------------------------------------------------
# V24 + V26_AG P2: proactive knot-term equalization & fast step feasibility estimation
def _knot_terms(tq, rt, data: np.ndarray, step_mm: float, sig=(), paper_z: float = 0.0):
    info = _firmware_infos(rt)["FIRMWARE_INFO"]
    scale = info["spr"] * np.asarray(info["ti"], float) / 360.0
    src = _cap_dense_rows_for_v21(data, paper_z=paper_z)
    try:
        d = tq.tao_d1_theo_buoc(src[:, :3], src[:, 3:6], list(range(len(src))), float(step_mm))
    except Exception:
        # Handle step 3/4 mm remainder >= 2 mm during shaving by extending air tail slightly
        if src[-1, 2] > float(paper_z) + 0.3:
            last_p = _forward_march_last(tq, src[:, :3], float(step_mm))
            v = src[-1, :3] - last_p
            xy2 = float(v[0] * v[0] + v[1] * v[1])
            step = float(step_mm)
            if xy2 < step * step:
                ext = -float(v[2]) + math.sqrt(max(step * step - xy2, 0.0)) + max(step * 1e-5, 1e-4)
                if 0.0 < ext < step:
                    end = src[-1].copy()
                    end[2] += ext
                    if end.shape[0] > 6:
                        end[6] += ext / 20.0
                    src = np.vstack([src, end])
                    try:
                        d = tq.tao_d1_theo_buoc(src[:, :3], src[:, 3:6], list(range(len(src))), step)
                    except Exception:
                        return None
                else:
                    return None
            else:
                return None
        else:
            return None
    Q, err, jumps = _cached_ik(tq, d["P"], d["RPY"], tq.Q_NHA, sig)
    if err or jumps:
        return None
    pk = np.degrees(np.asarray(Q)) * scale
    idx = np.array([min(int(str(l).split("–")[0]), len(data) - 1) for l in d["labels"]])
    v = np.r_[0.0, np.abs(np.diff(pk, axis=0)).max(1)] / min(info["vmax"], info["fmax"])
    a = np.r_[0.0, np.sqrt(np.abs(np.diff(pk, n=2, axis=0)).max(1) / info["amax"]), 0.0]
    return dict(n=len(pk), idx=idx, term=np.maximum(v, a), pk=pk, vp=min(info["vmax"], info["fmax"]), ap=info["amax"])


def estimate_step_feasibility(rows: np.ndarray, v21_dir: Path | str, step_mm: float = 2.0,
                              paper_z: float = 0.0, speed_scale: float = 1.0, uniform: bool = False) -> Optional[Dict[str, Any]]:
    """Fast 1-IK estimate of a d1 step: n_knots, max/p90/p95 knot term, and estimated writing time
    (automatically uses non-uniform smoothed sum for v2_2, or uniform max*(n-1) for v2_1)."""
    def run(bundle):
        st = _knot_terms(bundle["tq"], bundle["rt"], np.asarray(rows, float), float(step_mm), bundle["sig"], paper_z=paper_z)
        if st is None:
            return dict(status="LOI_IK")
        n = int(st["n"])
        t_max = float(st["term"].max())
        t_p95 = float(np.percentile(st["term"], 95))
        t_p90 = float(np.percentile(st["term"], 90))
        use_v22 = _is_v22_rt(bundle["rt"]) and (not bool(uniform))
        sp = max(float(speed_scale), 0.1) if _is_v22_rt(bundle["rt"]) else 1.0
        if use_v22:
            v22_sum = _estimate_v22_d1_sum_s(st["pk"], st["vp"], st["ap"]) / sp
            est_max = round(1.30 * v22_sum + 6.0, 1)
            est_p95 = round(1.18 * v22_sum + 6.0, 1)
            est_p90 = round(1.10 * v22_sum + 6.0, 1)
        else:
            est_max = round(1.30 * t_max * max(n - 1, 1) / sp + 6.0, 1)
            est_p95 = round(1.30 * t_p95 * max(n - 1, 1) / sp + 6.0, 1)
            est_p90 = round(1.30 * t_p90 * max(n - 1, 1) / sp + 6.0, 1)
        return dict(
            status="OK",
            step_mm=float(step_mm),
            n_knots=n,
            non_uniform=use_v22,
            term_max=t_max,
            term_p95=t_p95,
            term_p90=t_p90,
            est_max_s=est_max,
            est_p95_s=est_p95,
            est_p90_s=est_p90,
        )
    return _with_v21(v21_dir, run)


def shave_for_one_file(rows: np.ndarray, v21_dir: Path | str, step_mm: float = 2.0, target_s: float = 520.0,
                       paper_z: float = 0.0, max_paper_dev_mm: float = 0.6, max_iter: int = 24,
                       max_press_dev_mm: float = 0.8, proactive: bool = False):
    """Equalize hotspot knot terms that set v2_1's uniform time step.
    - When `proactive=True`, smoothly reduces hotspots above p90 (even if already under target_s) to reduce both
      segment count and writing time while strictly enforcing:
        * on-paper XY deviation <= max_paper_dev_mm (0.6 mm)
        * on-paper Z press deviation <= max_press_dev_mm (0.8 mm)
        * pen-up Z NEVER lowered (new[air, 2] >= rows[air, 2])
    - Always runs air-only smoothing first; touches pen-down rows only when air-only smoothing stalls."""
    from scipy.ndimage import gaussian_filter1d
    rows = np.asarray(rows, float)

    def run(bundle):
        tq, rt, sig = bundle["tq"], bundle["rt"], bundle["sig"]
        D = rows.copy()
        best_D = rows.copy()
        best_st = None
        best_est = float("inf")
        air = rows[:, 2] > float(paper_z) + 0.3
        s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(rows[:, :3], axis=0), axis=1))]
        s_total = float(s[-1])
        # Uniform 0.25 mm arc-length grid so Gaussian smoothing has true millimeter width on BOTH dense paper & sparse air!
        ds_u = 0.25
        n_u = max(int(math.ceil(s_total / ds_u)) + 1, 8)
        s_u = np.linspace(0.0, max(s_total, 1e-6), n_u)
        hist = []
        air_only = (float(max_paper_dev_mm) <= 0.0 and float(max_press_dev_mm) <= 0.0)
        allow_paper = False
        stall = 0
        alpha = 0.65
        p90_floor = None
        for it in range(max_iter):
            st = _knot_terms(tq, rt, D, step_mm, sig, paper_z=paper_z)
            if st is None:
                return best_D, dict(status="LOI_IK" if best_est == float("inf") else "SHAVED",
                                    iterations=it, est_history_s=hist)
            n = st["n"]
            term = st["term"]
            tmax = float(term.max())
            p90 = float(np.percentile(term, 90))
            if p90_floor is None:
                p90_floor = p90
            est = 1.30 * tmax * max(n - 1, 1) + 6.0
            hist.append(round(est, 1))
            improved = est < best_est * 0.997
            if est < best_est:
                best_est = est
                best_D = D.copy()
                best_st = st
            elif len(hist) > 1 and est > best_est * 1.10 and best_st is not None:
                # Severe overshoot only: revert D and st to best_D / best_st and damp alpha
                # (small phase-shift bumps <= +10% are shaved directly on the next iteration!)
                D = best_D.copy()
                st = best_st
                n = st["n"]
                term = st["term"]
                tmax = float(term.max())
                p90 = float(np.percentile(term, 90))
                alpha = max(0.15, alpha * 0.55)

            dt_goal = (target_s - 6.0) / (1.30 * max(n - 1, 1))
            if proactive:
                # Proactive goal: push max knot term down toward p90 (or at least dt_goal)
                dt_t = min(dt_goal, max(p90_floor * 1.04, p90 * 1.02))
            else:
                dt_t = dt_goal

            if tmax <= dt_t:
                break
            if len(hist) > 1:
                if improved:
                    stall = 0
                else:
                    stall += 1
                    if stall >= 2 and (not allow_paper) and (not air_only):
                        allow_paper, stall, alpha = True, 0, 0.70
                        if best_st is not None:
                            D = best_D.copy()
                            st = best_st
                            n = st["n"]
                            term = st["term"]
                            tmax = float(term.max())
                            p90 = float(np.percentile(term, 90))
                    elif stall >= (3 if air_only else 5):
                        break

            hot = np.flatnonzero(term > max(dt_t, 0.70 * tmax))
            if not len(hot):
                hot = np.flatnonzero(term > dt_t)
            w = np.zeros(len(D))
            w_rpy = np.zeros(len(D))
            for k in hot:
                i = st["idx"][min(int(k), len(st["idx"]) - 1)]
                span_mm = max(7.5, 3.2 * step_mm) if air[i] else max(5.5, 2.4 * step_mm)
                sig_mm = max(3.0, 1.4 * step_mm) if air[i] else max(2.2, 1.1 * step_mm)
                m = np.abs(s - s[i]) < span_mm
                w[m] = np.maximum(w[m], np.exp(-0.5 * ((s[m] - s[i]) / sig_mm) ** 2))
                # V29 R1: wider smooth envelope for RPY to erase wrist acceleration spikes without shifting ink
                span_r = max(12.0, 5.0 * step_mm)
                sig_r = max(5.0, 2.2 * step_mm)
                mr = np.abs(s - s[i]) < span_r
                w_rpy[mr] = np.maximum(w_rpy[mr], np.exp(-0.5 * ((s[mr] - s[i]) / sig_r) ** 2))
            if (not allow_paper) or air_only:
                w *= air
                w_rpy *= air
                if float(w.max()) < 0.05 and float(w_rpy.max()) < 0.05:
                    if air_only:
                        break
                    allow_paper, stall, alpha = True, 0, 0.70
                    D = best_D.copy()
                    continue
            w *= alpha
            w_rpy *= alpha

            rpy = np.degrees(np.unwrap(np.radians(D[:, 3:6]), axis=0))
            # Arc-length-true Gaussian filter (independent of dense-vs-sparse sample spacing)
            sig_mm_smooth = step_mm * (1.25 if not allow_paper else 1.05)
            sig_u = max(sig_mm_smooth / ds_u, 1.0)
            sig_u_rpy = max((step_mm * (3.5 if not allow_paper else 2.8)) / ds_u, 2.0)
            s_cur = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(D[:, :3], axis=0), axis=1))]
            s_cur_end = max(float(s_cur[-1]), 1e-6)
            s_u_cur = np.linspace(0.0, s_cur_end, n_u)
            sm_xyz = np.empty((len(D), 3))
            sm_rpy = np.empty((len(D), 3))
            for c_idx in range(3):
                sm_xyz[:, c_idx] = np.interp(s_cur, s_u_cur, gaussian_filter1d(np.interp(s_u_cur, s_cur, D[:, c_idx]), sig_u, mode="nearest"))
                sm_rpy[:, c_idx] = np.interp(s_cur, s_u_cur, gaussian_filter1d(np.interp(s_u_cur, s_cur, rpy[:, c_idx]), sig_u_rpy, mode="nearest"))
            new = np.c_[D[:, :3] * (1.0 - w[:, None]) + sm_xyz * w[:, None],
                        rpy * (1.0 - w_rpy[:, None]) + sm_rpy * w_rpy[:, None]]
            # V30 Part A: NO transverse on-paper U-turn widening (accuracy-first; air-only first,
            # on-paper touch only when strictly required to fit <= 30,000 segments in 1 file)
            # Hard bound 1: pen-up Z NEVER lowered
            new[air, 2] = np.maximum(new[air, 2], rows[air, 2])
            # Hard bound 2: on-paper press depth changed at most max_press_dev_mm
            dz = np.clip(new[~air, 2] - rows[~air, 2], -max_press_dev_mm, max_press_dev_mm) if allow_paper else 0.0
            new[~air, 2] = rows[~air, 2] + dz
            # Hard bound 3: on-paper XY moved at most max_paper_dev_mm
            dev = np.linalg.norm(new[:, :2] - rows[:, :2], axis=1)
            over = (~air) & (dev > max_paper_dev_mm)
            if over.any():
                f = (max_paper_dev_mm / dev[over])[:, None]
                new[over, :2] = rows[over, :2] + (new[over, :2] - rows[over, :2]) * f
            D[:, :6] = new
            D[0], D[-1] = rows[0], rows[-1]

        dev = np.linalg.norm(best_D[:, :2] - rows[:, :2], axis=1)
        z_dev = np.abs(best_D[:, 2] - rows[:, 2])
        return best_D, dict(
            status="SHAVED",
            proactive=bool(proactive),
            iterations=len(hist),
            est_history_s=hist,
            paper_dev_max_mm=round(float(dev[~air].max()) if (~air).any() else 0.0, 3),
            press_dev_max_mm=round(float(z_dev[~air].max()) if (~air).any() else 0.0, 3),
            air_dev_max_mm=round(float(dev[air].max()) if air.any() else 0.0, 3),
            air_z_lowered_mm=round(float(np.maximum(rows[air, 2] - best_D[air, 2], 0.0).max()) if air.any() else 0.0, 6),
            pen_down_touched=bool(allow_paper),
            p90_term_s=round(float(p90_floor), 6) if p90_floor is not None else None,
        )

    r = _with_v21(v21_dir, run)
    return (rows, dict(status="SKIPPED_V21_NOT_FOUND")) if r is None else r


def refine_mixed_d1_for_z_safety(
    dense_rows: np.ndarray,
    cfg: Dict[str, Any],
    v21_dir: Path | str,
    base_step_mm: float = 3.0,
    target_b1_z_mm: float = 1.55,
    max_overshoot_mm: float = 1.60,
    max_iters: int = 8,
) -> Tuple[np.ndarray, Dict[str, Any]]:
    """V42.5 — Bước d1 hỗn hợp (Mixed adaptive d1 knots via v2_2 spacing=0):
    Starts from uniform `base_step_mm` (3.0 mm) knots and locally inserts 1.5 mm / 1.0 mm
    midpoints ONLY inside knot intervals where B1 Z deviation or full-file Z_min overshoot
    exceeds safety limits, keeping 3.0 mm everywhere else and preserving exact arc-length
    pen-axis orientation SLERP from the dense reference trajectory D_u (0 deg B3x distortion!)."""
    from scipy.spatial import cKDTree
    from .d1_curve import robot_curve
    from .accuracy_audit import evaluate_b1_spline_accuracy, evaluate_full_file_z_min, _axes_from_rpy
    from .robot_d1_export import effective_z_offset_mm, tool_R_for_axis, R_to_rpy, _slerp_unit

    D = np.asarray(dense_rows, float)
    if len(D) < 4:
        return D.copy(), dict(status="TOO_SHORT", passes=False)
    paper_z_eff = float(cfg.get("paper_z_robot_mm", 0.0)) + effective_z_offset_mm(cfg)
    sp_sc = float(cfg.get("v22_speed_scale", 1.0))
    unif_fl = bool(cfg.get("_force_uniform_timing", False))

    # Build arc-length parameterization of dense reference curve
    ds_d = np.linalg.norm(np.diff(D[:, :3], axis=0), axis=1)
    keep_d = np.r_[True, ds_d > 1e-9]
    if not keep_d[-1]:
        keep_d[-1] = True
    D_u = D[keep_d]
    s_d = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(D_u[:, :3], axis=0), axis=1))]
    from tich_hop.he_truc import giay_sang_base
    placement, _ = giay_sang_base(cfg)
    A_d = _axes_from_rpy(D_u[:, 3:6]) @ placement
    rpy_d = np.degrees(np.unwrap(np.radians(D_u[:, 3:6]), axis=0))
    t_d = D_u[:, 6] if D_u.shape[1] > 6 else np.linspace(0.0, 1.0, len(D_u))
    s_end = float(s_d[-1])

    # Initial base knots at base_step_mm (3.0 mm) — keep EXACT base_kn rows (preserves IK validity & 0.000 handoff!)
    base_kn, kn_rep = to_d1_knots(D, v21_dir, step_mm=float(base_step_mm), paper_z=paper_z_eff)
    if kn_rep.get("status") != "D1_KNOTS" or len(base_kn) < 3:
        n_seed = max(int(math.ceil(s_end / max(float(base_step_mm), 0.5))) + 1, 3)
        s_seed = np.linspace(0.0, s_end, n_seed)
        P_s0 = np.column_stack([np.interp(s_seed, s_d, D_u[:, c]) for c in range(3)])
        R_s0 = np.column_stack([np.interp(s_seed, s_d, rpy_d[:, c]) for c in range(3)])
        T_s0 = np.interp(s_seed, s_d, t_d)
        cur_rows = np.c_[P_s0, R_s0, T_s0]
        cur_rows[0, :6] = D[0, :6]
        cur_rows[-1, :6] = D[-1, :6]
        cur_s = s_seed.copy()
    else:
        cur_rows = np.asarray(base_kn, float).copy()
        cur_rows[0, :6] = D[0, :6]
        cur_rows[-1, :6] = D[-1, :6]
        # Monotonic forward arc-length mapping of each base knot onto D_u
        cur_s = np.zeros(len(cur_rows), float)
        cur_s[0] = 0.0
        cur_s[-1] = s_end
        j_cur = 0
        for k_m in range(1, len(cur_rows) - 1):
            j_hi = min(len(D_u), int(np.searchsorted(s_d, s_d[j_cur] + 2.5 * float(base_step_mm) + 4.0, side="right")))
            j_hi = max(j_hi, min(len(D_u), j_cur + 24))
            sub_p = D_u[j_cur:j_hi, :3]
            d_loc = np.linalg.norm(sub_p - cur_rows[k_m, :3], axis=1)
            b_i = j_cur + int(np.argmin(d_loc))
            if float(d_loc[b_i - j_cur]) > 1.5:
                d_all = np.linalg.norm(D_u[j_cur:, :3] - cur_rows[k_m, :3], axis=1)
                b_i = j_cur + int(np.argmin(d_all))
            s_val = float(s_d[b_i])
            if s_val <= cur_s[k_m - 1] + 1e-4:
                s_val = min(s_end - 1e-4 * (len(cur_rows) - 1 - k_m), cur_s[k_m - 1] + 0.5)
            cur_s[k_m] = s_val
            j_cur = min(b_i, len(D_u) - 1)
        for k_m in range(len(cur_s) - 2, 0, -1):
            if cur_s[k_m] >= cur_s[k_m + 1] - 1e-4:
                cur_s[k_m] = max(cur_s[k_m - 1] + 1e-4, cur_s[k_m + 1] - 0.5)

    n_base = len(cur_rows)
    tree_d = cKDTree(D_u[:, :3])
    on_d = D_u[:, 2] <= paper_z_eff + 0.05
    press_max_d = float(max(0.0, -(D_u[on_d, 2].min() - paper_z_eff))) if on_d.any() else 0.0
    cfg0 = dict(cfg, d1_step_mm=0.0)

    def _unwrap_to_ref(rpy_deg: np.ndarray, ref_deg: np.ndarray) -> np.ndarray:
        diff = (rpy_deg - ref_deg + 180.0) % 360.0 - 180.0
        return ref_deg + diff

    def _sample_row_at_s(s_mid: float, r0: np.ndarray, r1: np.ndarray) -> Tuple[np.ndarray, float]:
        """Interpolate exact XYZ, SLERP pen axis from D_u at arc-length s_mid, and continuous RPY."""
        s_q = float(np.clip(s_mid, 0.0, s_end))
        p_use = np.array([np.interp(s_q, s_d, D_u[:, c]) for c in range(3)], float)
        if (float(np.linalg.norm(p_use - r0[:3])) <= 0.06
                or float(np.linalg.norm(p_use - r1[:3])) <= 0.06):
            p_use = 0.5 * (r0[:3] + r1[:3])
        j_s = int(np.searchsorted(s_d, s_q, side="right")) - 1
        j_s = max(0, min(j_s, len(D_u) - 2))
        ds_seg = float(s_d[j_s + 1] - s_d[j_s])
        frac = float(np.clip((s_q - float(s_d[j_s])) / ds_seg, 0.0, 1.0)) if ds_seg > 1e-9 else 0.0
        a_mid = _slerp_unit(A_d[j_s], A_d[j_s + 1], frac)
        rpy_raw = R_to_rpy(placement @ tool_R_for_axis(a_mid))
        rpy_use = _unwrap_to_ref(rpy_raw, r0[3:6])
        t_use = float(np.interp(s_q, s_d, t_d))
        if t_use <= float(r0[6]) or t_use >= float(r1[6]):
            t_use = 0.5 * (float(r0[6]) + float(r1[6]))
        return np.r_[p_use, rpy_use, t_use], s_q

    best_rows = cur_rows.copy()
    last_b1_z = None
    last_ff_ov = None
    inserted_total = 0

    for it in range(max_iters):
        npk = 16
        curve = robot_curve(
            cur_rows, step=0.0, n_per_knot=npk, v21_dir=v21_dir,
            speed_scale=sp_sc, uniform=unif_fl, check_timer4=False,
            firmware_max_segments=int(cfg.get("firmware_max_segments", 30000)),
            toc_do_v39=False,
            tach_file_theo_su_kien=bool(cfg.get("tach_file_theo_su_kien", False)),
        )
        if curve.get("status") != "V21_OFFLINE_IDEAL_AND_LSPB_NOT_PHYSICAL":
            return best_rows, dict(status="CURVE_FAILED", detail=curve.get("status"), passes=False)
        xyz = np.asarray(curve["xyz"], float)
        n_int = len(cur_rows) - 1
        _, near_idx = tree_d.query(xyz, k=1)
        z_err_all = np.abs(xyz[:, 2] - D_u[near_idx, 2])
        on_sim = (xyz[:, 2] <= paper_z_eff + 0.35) | (D_u[near_idx, 2] <= paper_z_eff + 0.05)
        z_err_paper = np.where(on_sim, z_err_all, 0.0)
        int_b1_z = np.zeros(n_int, float)
        int_z_ov = np.zeros(n_int, float)
        for i_k in range(n_int):
            j0 = i_k * npk
            j1 = min((i_k + 1) * npk + 1, len(xyz))
            if j1 > j0:
                int_b1_z[i_k] = float(z_err_paper[j0:j1].max())
                int_z_ov[i_k] = max(0.0, -(float(xyz[j0:j1, 2].min()) - paper_z_eff) - press_max_d)

        ff_rep = evaluate_full_file_z_min(cur_rows, 0.0, cfg0, max_overshoot_mm=float(max_overshoot_mm), toc_do_v39=False)
        b1_max_fast = float(int_b1_z.max()) if n_int else 0.0
        ff_ok = bool(ff_rep.get("passes_z_safety_gate", False))
        last_b1_z = b1_max_fast
        last_ff_ov = ff_rep.get("z_overshoot_beyond_press_max_mm")
        best_rows = cur_rows.copy()

        if b1_max_fast <= 1.58 and ff_ok:
            b1_full = evaluate_b1_spline_accuracy(cur_rows, D, cfg0, step_mm=0.0, n_per_knot=20, toc_do_v39=False)
            b1_z_exact = float((b1_full.get("z_mm") or {}).get("max", 0.0)) if b1_full.get("status") == "OK" else b1_max_fast
            last_b1_z = b1_z_exact
            if b1_z_exact <= 1.595:
                chords = np.linalg.norm(np.diff(cur_rows[:, :3], axis=0), axis=1)
                return cur_rows, dict(
                    status="MIXED_D1_Z_SAFE",
                    passes=True,
                    base_step_mm=float(base_step_mm),
                    iterations=it + 1,
                    n_base_knots=int(n_base),
                    n_mixed_knots=int(len(cur_rows)),
                    inserted_knots=int(inserted_total),
                    chord_min_mm=round(float(chords.min()), 3),
                    chord_p50_mm=round(float(np.median(chords)), 3),
                    chord_max_mm=round(float(chords.max()), 3),
                    b1_z_max_mm=round(b1_z_exact, 3),
                    z_full_overshoot_mm=last_ff_ov,
                )

        thr = min(float(target_b1_z_mm), 1.45)
        bad = (int_b1_z > thr) | (int_z_ov > thr)
        if not bad.any():
            if n_int > 0:
                bad[int(np.argmax(int_b1_z))] = True
                if not ff_ok:
                    wp = str(ff_rep.get("worst_phase") or "")
                    if wp == "d":
                        bad[:min(3, n_int)] = True
                    elif wp == "d2":
                        bad[max(0, n_int - 3):] = True
                    else:
                        bad[int(np.argmax(int_z_ov))] = True
        bad_exp = bad.copy()
        if n_int > 1:
            bad_exp[:-1] |= bad[1:]
            bad_exp[1:] |= bad[:-1]
            if n_int > 2:
                bad_exp[:-2] |= bad[2:]
                bad_exp[2:] |= bad[:-2]
        ax_cur = _axes_from_rpy(cur_rows[:, 3:6])
        new_rows_list = [cur_rows[0]]
        new_s_list = [float(cur_s[0])]
        added_here = 0
        for i_k in range(n_int):
            seg_len = float(np.linalg.norm(cur_rows[i_k + 1, :3] - cur_rows[i_k, :3]))
            ang_k = math.degrees(math.acos(float(np.clip(np.dot(ax_cur[i_k], ax_cur[i_k + 1]), -1.0, 1.0))))
            need_split = (seg_len > 0.95) or (ang_k > 3.5 and seg_len > 0.14)
            if bad_exp[i_k] and need_split:
                mid_row, s_mid_val = _sample_row_at_s(0.5 * (float(cur_s[i_k]) + float(cur_s[i_k + 1])), cur_rows[i_k], cur_rows[i_k + 1])
                if (float(np.linalg.norm(mid_row[:3] - cur_rows[i_k, :3])) > 0.06
                        and float(np.linalg.norm(mid_row[:3] - cur_rows[i_k + 1, :3])) > 0.06):
                    new_rows_list.append(mid_row)
                    new_s_list.append(s_mid_val)
                    added_here += 1
            new_rows_list.append(cur_rows[i_k + 1])
            new_s_list.append(float(cur_s[i_k + 1]))
        if added_here == 0:
            break
        cur_rows = np.asarray(new_rows_list, float)
        cur_s = np.asarray(new_s_list, float)
        for k_t in range(1, len(cur_rows)):
            if cur_rows[k_t, 6] <= cur_rows[k_t - 1, 6]:
                cur_rows[k_t, 6] = cur_rows[k_t - 1, 6] + 1e-5
        inserted_total += added_here

    chords = np.linalg.norm(np.diff(best_rows[:, :3], axis=0), axis=1)
    return best_rows, dict(
        status="MIXED_D1_MAX_ITERS",
        passes=False,
        base_step_mm=float(base_step_mm),
        iterations=max_iters,
        n_base_knots=int(n_base),
        n_mixed_knots=int(len(best_rows)),
        inserted_knots=int(inserted_total),
        chord_min_mm=round(float(chords.min()), 3) if len(chords) else 0.0,
        chord_max_mm=round(float(chords.max()), 3) if len(chords) else 0.0,
        b1_z_max_mm=round(float(last_b1_z), 3) if last_b1_z is not None else None,
        z_full_overshoot_mm=last_ff_ov,
    )
