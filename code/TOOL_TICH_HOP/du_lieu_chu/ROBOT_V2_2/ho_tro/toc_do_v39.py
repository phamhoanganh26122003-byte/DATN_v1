# v39_toc_do
"""V39 TỐC ĐỘ — chia lại thời gian tối ưu (TOPP) dọc ĐÚNG đường cong bậc 5 của V38.

Nguyên tắc an toàn:
- Công tắc `bat` trong toc_do_v39.json (mặc định false). Tắt -> plan_auto_cycle trả về đúng từng số như V38.
- Hình học KHÔNG đổi: dùng chính spline bậc 5 q(u) mà V38 dựng (u = thời gian V38), chỉ đổi u(t) đơn điệu.
  => đường đi trên giấy giống V38 (khác biệt chỉ do lấy mẫu 20 ms + làm tròn xung).
- Giới hạn từng khớp (xung/s, xung/s^2, xung/s^3) không vượt trần firmware; vận tốc <= 80 % của 4200 xung/s.
- Trên giấy: u' <= he_so_toc_do_tren_giay (1,0 = đúng tốc độ đầu bút V38 tại từng điểm -> nét mực không đổi).
- Pha d (gốc -> điểm đầu) và d2 (điểm cuối -> gốc) giữ đúng nhịp V38.
- Tổng xung/s cả 6 trục <= xung_tong_toi_da_s và mô phỏng hàng đợi COM 250000 baud không cạn (RTT kiểm).
- Kiểm lại trên kế hoạch đã lượng tử (đúng các phép kiểm của V38) + jerk + Timer4; không đạt -> giữ kế hoạch V38.
"""
import hashlib
import json
import math
import os
import pickle
from pathlib import Path

import numpy as np

try:  # nạp ngay khi realtime.py nạp module này (đường dẫn ho_tro còn trong sys.path)
    import dh_thuan as _fk
except ImportError:  # pragma: no cover
    _fk = None

CAU_HINH_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "toc_do_v39.json")
try:
    _CODE_SHA256 = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()[:16]
except Exception:  # pragma: no cover
    _CODE_SHA256 = "v39t2"

MAC_DINH = {
    "bat": False,
    "v_khop_xung_s": [3360.0] * 6,
    "a_khop_xung_s2": [1197.6] * 6,
    "j_khop_xung_s3": [24000.0] * 6,
    "he_so_toc_do_tren_giay": 1.0,
    "z_giay_mm": 0.0,
    "xung_tong_toi_da_s": 2000.0,
    "rtt_kiem_ms": 8.0,
    "du_tru_hang_doi_ms": 50.0,
    "gui_goi_dau": False,
    "cache_dia": True,
    "tu_dong_tran_com": False,
    "dung_mo_hinh_mo_men": False,
    "cho_on_dinh_ha_but_s": 0.0,
}
# Trần cứng (không cấu hình vượt được): firmware v12/v34 vmax*0,998, amax*0,998; 80 % của 4200 xung/s.
TRAN_V = min(4000.0 * 0.998, 0.8 * 4200.0)
TRAN_A = 1200.0 * 0.998

_CACHE = {}
_CACHE_MAX = 128


def _cache_dir_path(cfg):
    if not bool(cfg.get("cache_dia", True)):
        return None
    env = os.environ.get("V39_CACHE_DIR")
    if env is not None:
        if env.strip() in ("", "0", "false", "False"):
            return None
        return Path(env)
    return Path(__file__).resolve().parents[2] / "CHUONG_TRINH" / "outputs" / "_cache_v39"


def doc_cau_hinh(override=None):
    cfg = dict(MAC_DINH)
    try:
        with open(os.environ.get("V39_TOC_DO_JSON") or CAU_HINH_FILE, "r", encoding="utf-8-sig") as f:
            raw = json.load(f)
        cfg.update({k: v for k, v in raw.items() if k in MAC_DINH})
    except FileNotFoundError:
        pass
    if override:
        cfg.update({k: v for k, v in dict(override).items() if k in MAC_DINH})
    cfg["bat"] = bool(cfg["bat"])
    cfg["gui_goi_dau"] = bool(cfg["gui_goi_dau"])
    cfg["cache_dia"] = bool(cfg.get("cache_dia", True))
    cfg["tu_dong_tran_com"] = bool(cfg.get("tu_dong_tran_com", False))
    cfg["dung_mo_hinh_mo_men"] = bool(cfg.get("dung_mo_hinh_mo_men", False))
    cfg["cho_on_dinh_ha_but_s"] = max(0.0, min(2.0, float(cfg.get("cho_on_dinh_ha_but_s", 0.0) or 0.0)))
    tran_a_cfg = 6000.0 if cfg["dung_mo_hinh_mo_men"] else TRAN_A
    for k, tran in (("v_khop_xung_s", TRAN_V), ("a_khop_xung_s2", tran_a_cfg), ("j_khop_xung_s3", math.inf)):
        arr = [float(x) for x in cfg[k]]
        if len(arr) != 6 or not all(math.isfinite(x) and x > 0 for x in arr):
            raise ValueError(f"toc_do_v39.json: {k} cần 6 số dương")
        cfg[k] = [min(x, tran) for x in arr]  # không bao giờ nới quá trần firmware
    cfg["he_so_toc_do_tren_giay"] = max(0.3, min(3.0, float(cfg["he_so_toc_do_tren_giay"])))
    cfg["xung_tong_toi_da_s"] = max(200.0, float(cfg["xung_tong_toi_da_s"]))
    return cfg


def tran_xung_theo_fw(info, cfg):
    """V39T2: Tự động chọn trần tổng xung/s theo khả năng firmware báo trong INFO.
    - Firmware cũ (eventcapacity < 255 hoặc chưa có evack=1): LUÔN chặn <= 2000 sự kiện/s để an toàn.
    - Firmware v39t2 (eventcapacity >= 255 và evack=1): nếu tu_dong_tran_com=True thì nâng trần lên 4000/s,
      còn không thì tôn trọng xung_tong_toi_da_s cấu hình (tối đa 4000/s)."""
    cap = int((info or {}).get("eventcapacity", 127))
    evack = bool((info or {}).get("evack", False))
    base = float(cfg["xung_tong_toi_da_s"])
    if cap >= 255 and evack:
        return min(4000.0, max(base, 4000.0) if cfg.get("tu_dong_tran_com") else base)
    return min(base, 2000.0)


# ---------------------------------------------------------------- TOPP
def _bounds(c, d, x, aJ):
    lo, hi = -1e300, 1e300
    for j in range(6):
        cj = c[j]
        if abs(cj) > 1e-12:
            a = d[j] * x
            l1 = (-aJ[j] - a) / cj
            l2 = (aJ[j] - a) / cj
            if l1 > l2:
                l1, l2 = l2, l1
            if l1 > lo:
                lo = l1
            if l2 < hi:
                hi = l2
    return lo, hi


def _mvc(q1, q2, vJ, aJ):
    n = len(q1)
    with np.errstate(divide="ignore", invalid="ignore"):
        xv = np.min(np.where(np.abs(q1) > 1e-12, (np.asarray(vJ)[None, :] / np.abs(q1)) ** 2, np.inf), axis=1)

    def feas(x):
        a = q2 * x[:, None]
        L = np.full(n, -np.inf)
        U = np.full(n, np.inf)
        ok = np.ones(n, bool)
        for j in range(6):
            c = q1[:, j]
            nz = np.abs(c) > 1e-12
            cs = np.where(nz, c, 1.0)
            l1 = (-aJ[j] - a[:, j]) / cs
            l2 = (aJ[j] - a[:, j]) / cs
            L = np.where(nz, np.maximum(L, np.minimum(l1, l2)), L)
            U = np.where(nz, np.minimum(U, np.maximum(l1, l2)), U)
            ok &= np.where(nz, True, np.abs(a[:, j]) <= aJ[j] * (1 + 1e-9))
        return ok & (L <= U)

    top = np.minimum(xv, 1e9)
    f = feas(top)
    lo = np.where(f, top, 0.0)
    for _ in range(45):
        mid = np.where(f, top, 0.5 * (lo + top))
        fm = feas(mid)
        lo = np.where(fm, mid, lo)
        top = np.where(fm, top, mid)
    return lo


def _topp_prep(u, q1, q2, aJ):
    """Tiền tính chính xác từng bit các mảng không đổi (du, nz, S, W, Wf, SW) dùng lại qua mọi vòng siết của _retime_once."""
    du = np.diff(u).tolist()
    nz = np.abs(q1) > 1e-12
    with np.errstate(divide="ignore", invalid="ignore"):
        S = np.where(nz, -q2 / np.where(nz, q1, 1.0), 0.0)
        W = np.where(nz, np.asarray(aJ, float)[None, :] / np.abs(np.where(nz, q1, 1.0)), np.inf)
    SW = [tuple((sj, wj) for sj, wj, z in zip(Si, Wi, Zi) if z) for Si, Wi, Zi in zip(S.tolist(), W.tolist(), nz.tolist())]
    Wf = np.where(nz, W, np.inf)
    return dict(du=du, nz=nz, S=S, Wf=Wf, SW=SW)


def _topp(u, q1, q2, vJ, aJ, xcap, x0=0.0, x1=0.0, xm_base=None, prep=None):
    """Tập điều khiển được ngược (kiểu TOPP-RA) rồi đi xuôi tham lam; x = (du/dt)^2 trên lưới u.
    x0, x1: (du/dt)^2 ở hai đầu (q' = 0 ở hai đầu spline nên khớp vẫn đứng yên).
    Với mỗi khớp, giới hạn gia tốc cho u'' là đoạn [s*x - w, s*x + w] (s = -q''/q', w = a/|q'|)."""
    base = _mvc(q1, q2, vJ, aJ) if xm_base is None else xm_base
    xm = np.minimum(base, xcap)
    xm[0] = min(xm[0], x0)
    xm[-1] = min(xm[-1], x1)
    n = len(u)
    if prep is None:
        prep = _topp_prep(u, q1, q2, aJ)
    du = prep["du"]
    nz = prep["nz"]
    S = prep["S"]
    Wf = prep["Wf"]
    SW = prep["SW"]
    # Đường nhanh (vector hóa): L(x), U(x) tại chính x = xm của từng điểm
    LX = np.max(np.where(nz, S * xm[:, None] - Wf, -np.inf), axis=1)
    UX = np.min(np.where(nz, S * xm[:, None] + Wf, np.inf), axis=1)
    LX = np.where(np.isfinite(LX), LX, -1e300).tolist()
    UX = np.where(np.isfinite(UX), UX, 1e300).tolist()
    X = xm.tolist()
    K = [0.0] * n
    K[-1] = X[-1]
    for i in range(n - 2, -1, -1):
        h, Kn, x = du[i], K[i + 1], X[i]
        L, U = LX[i], UX[i]
        inv2h = 0.5 / h
        if L <= U + 1e-9 and max(L, -x * inv2h) <= min(U, (Kn - x) * inv2h) + 1e-12:
            K[i] = x
            continue
        sw = SW[i]
        lo, hi = 0.0, x
        L = max((-wj for sj, wj in sw), default=-1e300)
        U = min((wj for sj, wj in sw), default=1e300)
        if not (L <= U + 1e-9 and max(L, 0.0) <= min(U, Kn * inv2h) + 1e-12):
            K[i] = 0.0
            continue
        for _ in range(40):
            m = 0.5 * (lo + hi)
            L = max((sj * m - wj for sj, wj in sw), default=-1e300)
            U = min((sj * m + wj for sj, wj in sw), default=1e300)
            if L <= U + 1e-9 and max(L, -m / (2 * h)) <= min(U, (Kn - m) / (2 * h)) + 1e-12:
                lo = m
            else:
                hi = m
        K[i] = lo
    x = [0.0] * n
    x[0] = min(X[0], K[0])
    for i in range(n - 1):
        xi = x[i]
        if xi == X[i]:
            L, U = LX[i], UX[i]
        else:
            sw = SW[i]
            L = max((sj * xi - wj for sj, wj in sw), default=-1e300)
            U = min((sj * xi + wj for sj, wj in sw), default=1e300)
        nx = min(xi + 2 * U * du[i], K[i + 1])
        x[i + 1] = max(nx, xi + 2 * L * du[i], 0.0)
    return np.asarray(x)


def _opening(x, w):
    """Lọc mở: min trượt rồi trung bình trượt cùng cửa sổ -> kết quả <= x tại mọi điểm, trơn hơn (giảm giật)."""
    if w < 3:
        return x
    from scipy.ndimage import minimum_filter1d, uniform_filter1d
    m = minimum_filter1d(x, size=w, mode="nearest")
    return np.minimum(uniform_filter1d(m, size=w, mode="nearest"), x)


def _time_of(u, x):
    v = np.sqrt(np.maximum(x, 0.0))
    return np.r_[0.0, np.cumsum(2 * np.diff(u) / np.maximum(v[:-1] + v[1:], 1e-12))]


# ---------------------------------------------------------------- lấy mẫu như _build_core V38
def _sample(S, u, tt, info, phase_ticks=0):
    tick = info["tick"]
    block = max(2, round(.02 * tick))
    total_target = round(tt[-1] * tick) + int(phase_ticks)
    count = max(2, total_target // block)
    last = round((total_target - (count - 1) * block) / 2)
    if last <= block // 2 and count > 2:
        count -= 1
        last = round((total_target - (count - 1) * block) / 2)
    ticks = np.full(count, block, dtype=np.int64)
    ticks[-1] = last
    blend = np.empty(count + 1, dtype=np.int64)
    blend[0] = block // 2
    for j in range(count):
        blend[j + 1] = ticks[j] - blend[j]
    if blend.min() < 0:
        raise ValueError("vùng nối âm")
    total_ticks = int(ticks.sum())
    clock = np.r_[0, np.cumsum(ticks)]
    t_grid = clock / tick * (tt[-1] / (total_ticks / tick))
    uu = np.interp(t_grid, tt, u)
    quantum = 256
    units = np.rint(S(uu) * quantum).astype(np.int64)
    units[0] = np.rint(S(u[0])).astype(np.int64) * quantum
    units[-1] = np.rint(S(u[-1])).astype(np.int64) * quantum
    delta = np.diff(units, axis=0)
    vel = delta / quantum / (ticks[:, None] / tick)
    ch = np.diff(np.vstack((np.zeros(6), vel, np.zeros(6))), axis=0)
    acc = ch / np.maximum(2 * blend[:, None] / tick, 1e-12)
    return dict(units=units, ticks=ticks, blend=blend, delta=delta, vel=vel, acc=acc, uu=uu, clock=clock,
                quantum=quantum, t_scale=tt[-1] / (total_ticks / tick))


def _jerk(acc, ticks, tick):
    """Độ giật giữa hai mốc nối liên tiếp (gia tốc LSPB đổi từng bậc tại mỗi đoạn 20 ms)."""
    return np.abs(np.diff(acc, axis=0)) / (ticks[:, None] / tick)


# ---------------------------------------------------------------- mô hình hàng đợi COM
def mo_phong_hang_doi(events, rtt=0.004, baud=250000, cap=127, batch=32, telem_hz=25, telem_bytes=60, hdr=16):
    """Mô phỏng realtime._send_event_stream + firmware lenhL/evByte (mỗi gói: header, chờ OK, payload, chờ OK).
    Trả về dư thời gian nhỏ nhất (s) giữa lúc gói tới Arduino và lúc hàng đợi trục đó cạn."""
    T = [np.cumsum([d for d, _ in ax]).astype(np.float64) / 2e6 for ax in events]
    n = [len(t) for t in T]
    byte = 10.0 / baud
    tel = 1.0 + telem_hz * telem_bytes * byte
    loaded = [min(cap, k) for k in n]
    t = 0.0
    slack, worst = math.inf, None
    guard = 0
    while True:
        cand = [a for a in range(6) if loaded[a] < n[a]]
        if not cand:
            break
        guard += 1
        if guard > 5_000_000:
            break
        a = min(cand, key=lambda m: T[m][loaded[m] - 1])
        cnt = min(batch, n[a] - loaded[a])
        consumed = int(np.searchsorted(T[a], t, side="right"))
        if loaded[a] - consumed + cnt > cap:
            need = loaded[a] - consumed + cnt - cap
            t_room = T[a][consumed + need - 1]
            t = max(t + hdr * byte + rtt * tel, min(t_room, t + hdr * byte + rtt * tel + 0.005))
            continue
        t_arr = t + hdr * byte + rtt * tel + (3 * cnt + 2) * byte
        s = T[a][loaded[a] - 1] - t_arr
        if s < slack:
            slack, worst = s, (a + 1, round(t, 2))
        loaded[a] += cnt
        t = t_arr + rtt * tel
    return dict(du_tru_s=float(slack), truc=None if worst is None else worst[0], tai_s=None if worst is None else worst[1])


def mo_phong_goi_dau(events, rtt=0.004, baud=250000, cap=127, batch=32, telem_hz=25, telem_bytes=60, hdr=16):
    """Mô phỏng _send_event_stream_goi_dau: header gói kế tiếp đi liền sau payload gói hiện tại
    (mỗi gói tốn tx(payload+header) + 1 RTT thay vì 2 RTT)."""
    T = [np.cumsum([d for d, _ in ax]).astype(np.float64) / 2e6 for ax in events]
    n = [len(t) for t in T]
    byte = 10.0 / baud
    tel = 1.0 + telem_hz * telem_bytes * byte
    loaded = [min(cap, k) for k in n]
    t = 0.0
    slack, worst = math.inf, None
    guard = 0
    first = True
    while True:
        cand = [a for a in range(6) if loaded[a] < n[a]]
        if not cand:
            break
        guard += 1
        if guard > 5_000_000:
            break
        a = min(cand, key=lambda m: T[m][loaded[m] - 1])
        cnt = min(batch, n[a] - loaded[a])
        if first:  # header đầu tiên đi riêng
            t += hdr * byte + rtt * tel
            first = False
        consumed = int(np.searchsorted(T[a], t, side="right"))
        if loaded[a] - consumed + cnt > cap:
            need = loaded[a] - consumed + cnt - cap
            t_room = T[a][consumed + need - 1]
            t = max(t + hdr * byte + rtt * tel, min(t_room, t + hdr * byte + rtt * tel + 0.005))
            continue
        t_arr = t + (3 * cnt + 2) * byte
        s_ = T[a][loaded[a] - 1] - t_arr
        if s_ < slack:
            slack, worst = s_, (a + 1, round(t, 2))
        loaded[a] += cnt
        t = t_arr + hdr * byte + rtt * tel     # header kế tiếp đi liền, chờ OK header của nó
    return dict(du_tru_s=float(slack), truc=None if worst is None else worst[0], tai_s=None if worst is None else worst[1])


# ---------------------------------------------------------------- chính
def _paper_mask_u(u, knot_u, q_knots_deg, z_giay):
    if _fk is None:
        return None, None
    z = _fk.fk6_nhieu(np.radians(np.asarray(q_knots_deg, float)))[:, 2, 3]
    idx = np.clip(np.searchsorted(knot_u, u, side="right") - 1, 0, len(knot_u) - 2)
    on = ((z[idx] < z_giay) | (z[idx + 1] < z_giay)) & (u >= knot_u[0]) & (u <= knot_u[-1])
    return on, float(np.mean(z < z_giay))


def _disk_cache_hash(pulse_knots, q_knots_deg, plan38, speed_scale, cfg, info, max_doan, need_t4):
    cfg_key = {k: v for k, v in cfg.items() if k != "cache_dia"}
    h = hashlib.sha256()
    h.update(_CODE_SHA256.encode("ascii"))
    h.update(np.ascontiguousarray(pulse_knots, dtype="<f8").tobytes())
    h.update(np.ascontiguousarray(q_knots_deg, dtype="<f8").tobytes())
    h.update(np.ascontiguousarray(plan38["knot_times"], dtype="<f8").tobytes())
    h.update(np.ascontiguousarray(plan38["ticks"], dtype="<i8").tobytes())
    meta = json.dumps(
        dict(
            s=float(speed_scale), cfg=cfg_key, tick=float(info["tick"]),
            vmax=float(info["vmax"]), fmax=float(info.get("fmax", 10000.0)),
            amax=float(info["amax"]), vmax_khop=(np.asarray(info["vmax_khop"], float).tolist() if info.get("vmax_khop") is not None else None), amax_khop=(np.asarray(info["amax_khop"], float).tolist() if info.get("amax_khop") is not None else None), max_doan=int(max_doan),
            ev=bool(info.get("eventstream")), cap=int(info.get("eventcapacity", 127)),
            evack=int(info.get("evack", 0)), t4=bool(need_t4),
        ),
        sort_keys=True,
    )
    h.update(meta.encode("utf-8"))
    return h.hexdigest()


def _disk_cache_load(cdir, digest):
    if cdir is None:
        return None
    p = cdir / f"v39_{digest}.pkl"
    if not p.is_file():
        return None
    try:
        with open(p, "rb") as f:
            obj = pickle.load(f)
        if isinstance(obj, tuple) and len(obj) == 2 and isinstance(obj[0], dict) and isinstance(obj[1], dict):
            return obj
    except Exception:
        pass
    return None


def _disk_cache_save(cdir, digest, plan_new, rep):
    if cdir is None:
        return
    try:
        cdir.mkdir(parents=True, exist_ok=True)
        tmp = cdir / f"v39_{digest}.{os.getpid()}.tmp"
        dst = cdir / f"v39_{digest}.pkl"
        with open(tmp, "wb") as f:
            pickle.dump((plan_new, rep), f, protocol=pickle.HIGHEST_PROTOCOL)
        os.replace(tmp, dst)
    except Exception:
        pass


def retime(plan38, pulse_knots, q_knots_deg, info, speed_scale=1.0, cfg=None, lich_xung=None, D1Profile=None,
           max_doan=30000):
    """Trả về (plan_moi, bao_cao). Ném ValueError nếu không đạt -> người gọi giữ plan V38.
    Nếu mô phỏng hàng đợi COM không đủ dư trữ: hạ trần tổng xung/s 15 %/lần (tối đa 4 lần)."""
    cfg = dict(cfg or doc_cau_hinh())
    cfg["xung_tong_toi_da_s"] = tran_xung_theo_fw(info, cfg)
    need_t4 = (lich_xung is not None and D1Profile is not None)
    d_t4 = _disk_cache_hash(pulse_knots, q_knots_deg, plan38, speed_scale, cfg, info, max_doan, True)
    d_cur = d_t4 if need_t4 else _disk_cache_hash(pulse_knots, q_knots_deg, plan38, speed_scale, cfg, info, max_doan, False)
    # Nếu cần check_timer4=False nhưng đã có bản đã kiểm Timer4+COM -> dùng ngay bản đã kiểm!
    hit = _CACHE.get(d_t4)
    if hit is None and not need_t4:
        hit = _CACHE.get(d_cur)
    cdir = _cache_dir_path(cfg)
    if hit is None:
        hit = _disk_cache_load(cdir, d_t4)
        if hit is not None:
            _CACHE[d_t4] = hit
        elif not need_t4:
            hit = _disk_cache_load(cdir, d_cur)
            if hit is not None:
                _CACHE[d_cur] = hit
    if hit is not None:
        return dict(hit[0]), dict(hit[1])
    last = None
    for k in range(5):
        try:
            new, rep = _retime_once(plan38, pulse_knots, q_knots_deg, info, speed_scale, cfg, lich_xung, D1Profile, max_doan)
            break
        except _LoiHangDoi as e:
            last = e
            cfg["xung_tong_toi_da_s"] = float(cfg["xung_tong_toi_da_s"]) * 0.85
            cfg["v_khop_xung_s"] = [v * 0.85 for v in cfg["v_khop_xung_s"]]
    else:
        raise ValueError(str(last))
    hd = rep.get("hang_doi_com") or {}
    v38_com_ok = hd.get("du_tru_v38_s", math.inf) >= hd.get("nguong_s", 0.0)
    if new["duration"] >= float(plan38["duration"]) - 1e-6:
        if v38_com_ok and float(cfg.get("cho_on_dinh_ha_but_s", 0.0) or 0.0) <= 1e-6:
            raise ValueError(f"không nhanh hơn V38 ({new['duration']:.1f} s >= {plan38['duration']:.1f} s)")
        # V38 KHÔNG qua kiểm hàng đợi COM hoặc người dùng bật chờ ổn định hạ bút -> giữ V39 an toàn hơn
        rep["chon_vi_an_toan_com"] = (not v38_com_ok)
    rep["xung_tong_dung_s"] = float(cfg["xung_tong_toi_da_s"])
    entry = (dict(new), dict(rep))
    _CACHE[d_cur] = entry
    while len(_CACHE) > _CACHE_MAX:
        _CACHE.pop(next(iter(_CACHE)))
    _disk_cache_save(cdir, d_cur, entry[0], entry[1])
    return dict(new), dict(rep)


class _LoiHangDoi(ValueError):
    pass


def _retime_once(plan38, pulse_knots, q_knots_deg, info, speed_scale, cfg, lich_xung, D1Profile, max_doan):
    from scipy.interpolate import make_interp_spline
    tick = float(info["tick"])
    s = float(speed_scale)
    kt = np.asarray(plan38["knot_times"], float)
    bnd = [(1, np.zeros(6)), (2, np.zeros(6))]
    S = make_interp_spline(kt, np.asarray(pulse_knots, float), k=5, axis=0, bc_type=(bnd, bnd))
    U_end = float(kt[-1])
    du = 0.002
    u = np.linspace(0.0, U_end, max(50, int(math.ceil(U_end / du)) + 1))
    q1 = S.derivative(1)(u)
    q2 = S.derivative(2)(u)
    q3 = S.derivative(3)(u)
    # hệ số trung điểm của từng khoảng lưới (sai số tích phân O(du^2) thay vì O(du))
    q1m = np.vstack((0.5 * (q1[:-1] + q1[1:]), q1[-1:]))
    q2m = np.vstack((0.5 * (q2[:-1] + q2[1:]), q2[-1:]))
    knot_u = kt[1:-1]
    # speed_scale s < 1 (thử 70 % / 85 %): mọi giới hạn nhân s, s^2, s^3 -> cả kế hoạch V39 chậm đều lại
    # V39T2-T6: hỗ trợ giới hạn RIÊNG từng khớp từ firmware INFO (vmax_khop / amax_khop) hoặc mô hình mô-men thật
    v_fw_6 = np.asarray(info.get("vmax_khop", [float(info["vmax"])] * 6), float)
    a_fw_6 = np.asarray(info.get("amax_khop", [float(info["amax"])] * 6), float)
    v_cfg_6 = np.asarray(cfg["v_khop_xung_s"], float)
    a_cfg_6 = np.asarray(cfg["a_khop_xung_s2"], float)
    j_cfg_6 = np.asarray(cfg["j_khop_xung_s3"], float)
    if bool(cfg.get("dung_mo_hinh_mo_men", False)):
        try:
            import gioi_han_dong_co as _ghdc
            _dm = _ghdc.doc_du_lieu_dong_co()
            _kq_dm = _ghdc.suy_ra_gioi_han_khop(_dm, info=info, cho_phep_du_lieu_gia=False)
            if _kq_dm.get("du_du_lieu") and not _kq_dm.get("la_du_lieu_gia"):
                v_cfg_6 = np.minimum(v_cfg_6, np.asarray(_kq_dm["v_khop_xung_s"], float))
                a_cfg_6 = np.asarray(_kq_dm["a_khop_xung_s2"], float)
                if _kq_dm.get("j_khop_xung_s3") is not None:
                    j_cfg_6 = np.asarray(_kq_dm["j_khop_xung_s3"], float)
        except Exception:
            pass
    vJ = np.minimum(v_cfg_6, np.minimum(v_fw_6, min(float(info["fmax"]), TRAN_V))) * s
    a_tran_6 = a_fw_6 if ("amax_khop" in info and np.any(a_fw_6 > TRAN_A + 1e-6)) else np.minimum(a_fw_6, TRAN_A)
    aJ = np.minimum(a_cfg_6, a_tran_6) * s ** 2
    jJ = j_cfg_6 * s ** 3
    R = float(cfg["xung_tong_toi_da_s"]) * s
    # u' của V38 ở tốc độ đầy đủ = 1/s (plan38 đã giãn theo speed_scale)
    xcap = np.full(len(u), np.inf)
    ends = (u < knot_u[0]) | (u > knot_u[-1])
    xcap[ends] = 1.0                                # pha d, d2: đúng nhịp V38 (V38 cũng không giãn d, d2 theo s)
    on, frac = _paper_mask_u(u, knot_u, q_knots_deg, float(cfg["z_giay_mm"]))
    if on is None:
        raise ValueError("không tính được FK để nhận biết đoạn chạm giấy")
    paper_cap = float(cfg["he_so_toc_do_tren_giay"]) ** 2   # u' = 1 là tốc độ đầu bút của V38 ở cùng hệ số s
    if frac == 0.0:
        # không thấy điểm nào dưới z_giay (vd. chạy khô nâng Z): an toàn -> cả d1 theo trần trên giấy
        on = (u >= knot_u[0]) & (u <= knot_u[-1])
    xcap[on] = np.minimum(xcap[on], paper_cap)
    # V38 cục bộ (để mọi giới hạn mới không bao giờ chặt hơn chính V38 đã kiểm tại cùng chỗ đó)
    from scipy.ndimage import maximum_filter1d
    t38 = np.asarray(plan38["ticks"], float)
    v38 = np.asarray(plan38["delta"], float) / float(plan38.get("quantum", 256)) / (t38[:, None] / tick)
    a38 = np.diff(np.vstack((np.zeros(6), v38, np.zeros(6))), axis=0) / np.maximum(2 * np.asarray(plan38["blend"], float)[:, None] / tick, 1e-12)
    j38 = maximum_filter1d(_jerk(a38, np.asarray(plan38["ticks"]), tick), size=11, axis=0, mode="nearest")
    g38 = maximum_filter1d(np.sum(np.abs(v38), axis=1), size=11, mode="nearest")
    clk38 = np.r_[0, np.cumsum(t38)] / tick                       # = u tại mốc đoạn V38
    u_j38 = clk38[1:len(j38) + 1]
    u_g38 = 0.5 * (clk38[:-1] + clk38[1:])
    # tổng xung/s cho phép theo u: max(cấu hình, V38 cục bộ)
    agg = np.sum(np.abs(q1), axis=1)
    Ru = np.full(len(u), R)          # trần tổng xung/s (đường COM) — chặt hơn cả V38 nếu cần
    with np.errstate(divide="ignore"):
        xcap = np.minimum(xcap, np.where(agg > 1e-9, (0.95 * Ru / agg) ** 2, np.inf))
        # giật do độ cong đường (q3 * u'^3) -> u' <= (J / |q3|)^(1/3)
        xj = np.min(np.where(np.abs(q3) > 1e-9, (0.9 * jJ[None, :] / np.abs(q3)) ** (2.0 / 3.0), np.inf), axis=1)
    floor0 = np.minimum(xcap, 0.8)       # sàn: không chậm hơn ~1,12 lần V38 cục bộ (trừ trần COM / khi kẹt)
    xcap = np.maximum(np.minimum(xcap, xj), floor0)
    # T9v2 công tắc mặc định tắt (0.0 s): vùng hãm êm trước khi hạ bút xuống giấy (tăng thời gian ổn định ~cho_on_dinh_ha_but_s
    # cho mỗi lần hạ bút mà KHÔNG gây bước nhảy vận tốc/gia tốc/giật; kiểm đủ V/A/J/COM/Timer4 trong TOPP)
    dwell_ha_but_s = float(cfg.get("cho_on_dinh_ha_but_s", 0.0) or 0.0)
    pd_u_list = []
    if dwell_ha_but_s > 1e-6 and frac > 0.0:
        pd_idx_u = np.flatnonzero((~on[:-1]) & on[1:]) + 1
        # Tạo vùng hãm mượt (raised-cosine) ngay trước mỗi mốc chạm giấy: tốc độ tại đáy ~0,25x (gia tốc ~16x nhỏ hơn)
        # Bề rộng vùng hãm tỉ lệ với dwell_ha_but_s để thời gian bổ sung xấp xỉ đúng dwell_ha_but_s mỗi lần hạ bút
        u_half = max(0.06, min(0.35, 0.70 * dwell_ha_but_s))
        w_notch = max(10, int(round(u_half / max(du, 1e-6))))
        for idx_p in pd_idx_u:
            u_p = float(u[idx_p])
            if not pd_u_list or (u_p - pd_u_list[-1]) > 0.05:
                pd_u_list.append(u_p)
                lo_n = max(0, int(idx_p) - w_notch)
                hi_n = min(len(u), int(idx_p) + max(4, w_notch // 2) + 1)
                tau_n = (np.arange(lo_n, hi_n) - int(idx_p)) / float(max(w_notch, 1))
                notch = 0.0625 + 0.9375 * (0.5 * (1.0 - np.cos(math.pi * np.clip(tau_n, -1.0, 1.0)))) ** 2
                xcap[lo_n:hi_n] = np.minimum(xcap[lo_n:hi_n], xcap[lo_n:hi_n] * notch)
                floor0[lo_n:hi_n] = np.minimum(floor0[lo_n:hi_n], xcap[lo_n:hi_n])
    margin = 0.95
    xm_base = _mvc(q1m, q2m, vJ * margin, aJ * margin)   # MVC không đổi giữa các vòng siết -> tính 1 lần
    prep_topp = _topp_prep(u, q1m, q2m, aJ * margin)     # Hệ số tuyến tính O(6) cho _topp -> tính 1 lần
    t_loc = 0.10                                   # cửa sổ làm trơn hồ sơ tốc độ (s) -> chống đổi gia tốc đột ngột
    rep = dict(cau_hinh=cfg, ty_le_diem_cham_giay=round(frac, 3), vong_lap=0)
    best = None
    prev_bad = None
    stuck = 0
    for it in range(40):
        x = _topp(u, q1m, q2m, vJ * margin, aJ * margin, xcap, x0=1.0, x1=1.0, xm_base=xm_base, prep=prep_topp)
        w = int(round(t_loc * float(np.sqrt(np.percentile(x, 90))) / max(u[1] - u[0], 1e-9))) | 1
        if w >= 3:  # trần trơn rồi TOPP lại: gia tốc khả thi và ít đổi dấu đột ngột
            x = _topp(u, q1m, q2m, vJ * margin, aJ * margin, np.minimum(xcap, _opening(x, w)), x0=1.0, x1=1.0, xm_base=xm_base, prep=prep_topp)
        tt = _time_of(u, x)
        if not np.all(np.isfinite(tt)) or tt[-1] <= 0:
            raise ValueError("TOPP không hội tụ (thời gian không hữu hạn)")
        sp = _sample(S, u, tt, info)
        vr = np.abs(sp["vel"]) / vJ[None, :]
        ar = np.abs(sp["acc"]) / aJ[None, :]
        J = _jerk(sp["acc"], sp["ticks"], tick)
        uj = sp["uu"][1:len(J) + 1]
        jl = np.maximum(jJ[None, :], j38[np.clip(np.searchsorted(u_j38, uj), 0, len(j38) - 1)] * 1.05)
        jr = J / jl
        useg = 0.5 * (sp["uu"][:-1] + sp["uu"][1:])
        aggs = np.sum(np.abs(sp["vel"]), axis=1) / np.interp(useg, u, Ru)
        dmax = int(np.max(np.abs(sp["delta"])))
        bad_v = np.flatnonzero(vr.max(1) > 1.0)
        bad_a = np.flatnonzero(ar.max(1) > 1.0)
        bad_j = np.flatnonzero(jr.max(1) > 1.0)
        bad_g = np.flatnonzero(aggs > 1.0)
        rep.update(vong_lap=it + 1, T=float(tt[-1]))
        if not (len(bad_v) or len(bad_a) or len(bad_j) or len(bad_g)) and dmax <= 32000:
            best = (x, tt, sp)
            break
        sig_bad = (tuple(bad_v), tuple(bad_a), tuple(bad_j), tuple(bad_g))
        stuck = stuck + 1 if sig_bad == prev_bad else 0
        prev_bad = sig_bad
        fac = np.ones(len(u))
        win_u = max(0.02, 0.15 * float(np.sqrt(np.max(x))))
        hit = np.zeros(len(u), bool)

        def squeeze(indices, ratios, power, uu_at):
            for k, r in zip(indices, ratios):
                f = 0.97 * max(0.6, (1.0 / max(r, 1.0)) ** power)
                uc = uu_at[min(k, len(uu_at) - 1)]
                lo = np.searchsorted(u, uc - win_u)
                hi = np.searchsorted(u, uc + win_u)
                fac[lo:hi] = np.minimum(fac[lo:hi], f)
                hit[lo:hi] = True
        squeeze(bad_v, vr.max(1)[bad_v], 2.0, useg)
        squeeze(bad_g, aggs[bad_g], 2.0, useg)
        squeeze(bad_a, ar.max(1)[bad_a], 1.0, sp["uu"])
        squeeze(bad_j, jr.max(1)[bad_j], 2.0 / 3.0, uj)
        if dmax > 32000:
            fac *= (32000.0 / dmax) ** 2 * 0.95
            hit[:] = True
        if stuck >= 1:  # kẹt ở sàn: hạ sàn đúng chỗ vi phạm (chấp nhận chậm hơn V38 cục bộ, vẫn an toàn)
            floor0 = np.where(hit, floor0 * 0.8, floor0)
        xcap = np.maximum(np.minimum(xcap, np.maximum(x, 1e-12) * fac), floor0)
    if best is None:
        raise ValueError("chưa đạt V/A/J/tổng xung sau 40 vòng siết cục bộ")
    x, tt, sp = best
    dw_added_s = 0.0
    if dwell_ha_but_s > 1e-6 and pd_u_list:
        rep["cho_on_dinh_ha_but"] = dict(cho_s=dwell_ha_but_s, so_lan=len(pd_u_list))

    # Timer4 (khoảng xung >= 20 us) + mô phỏng hàng đợi COM
    ev = None
    if lich_xung is not None and D1Profile is not None:
        def _nudge_half_pulse(sp_in, shift_sub=1):
            # Tránh đúng biên k+0.500000 xung tại điểm đảo chiều tĩnh (dịch +-1/256 xung ~ 0.0002..0.0035 độ, giữ nguyên đầu/cuối)
            u_new = sp_in["units"].copy()
            q_sub = int(sp_in["quantum"])
            half_q = q_sub // 2
            mid = u_new[1:-1]
            rem = mid % q_sub
            near_half = np.abs(rem - half_q) <= 1
            if np.any(near_half):
                mid[near_half] += int(shift_sub)
                u_new[1:-1] = mid
                out_sp = dict(sp_in)
                out_sp["units"] = u_new
                out_sp["delta"] = np.diff(u_new, axis=0)
                out_sp["vel"] = out_sp["delta"] / q_sub / (out_sp["ticks"][:, None] / tick)
                ch_ = np.diff(np.vstack((np.zeros(6), out_sp["vel"], np.zeros(6))), axis=0)
                out_sp["acc"] = ch_ / np.maximum(2 * out_sp["blend"][:, None] / tick, 1e-12)
                return out_sp
            return sp_in

        _t4_trials = (
            (1.0, 0, 1), (1.0, 0, -2), (1.0, 17, 1), (1.0, 41, -1),
            (0.9963, 29, 1), (0.9917, 67, -1), (0.9851, 113, 1), (0.9743, 179, -1),
        )
        for _t4, (_fac_t4, _ph_t4, _sh_t4) in enumerate(_t4_trials):
            prof = D1Profile(sp["units"] / sp["quantum"], sp["ticks"], sp["blend"], tick)
            try:
                _, ev = lich_xung.compile_events(prof)
                break
            except ValueError as e:
                if "Timer4" not in str(e):
                    raise
                if _fac_t4 < 1.0:
                    x = x * _fac_t4
                    tt = _time_of(u, x)
                sp = _sample(S, u, tt, info, phase_ticks=_ph_t4)
                sp = _nudge_half_pulse(sp, _sh_t4)
        else:
            raise ValueError("Timer4: không tách được khoảng xung >= 20 us")
        cap_fw = int(info.get("eventcapacity", 127))
        if cfg.get("gui_goi_dau"):
            hd = mo_phong_goi_dau(ev, rtt=float(cfg["rtt_kiem_ms"]) / 1000.0, cap=cap_fw)
        else:
            hd = mo_phong_hang_doi(ev, rtt=float(cfg["rtt_kiem_ms"]) / 1000.0, cap=cap_fw)
        hd["che_do"] = ("v39t2 (cap=255, evack=1, kèm header)" if (cap_fw >= 255 and info.get("evack") and cfg.get("gui_goi_dau"))
                        else ("header kế tiếp gửi kèm payload" if cfg.get("gui_goi_dau") else "chờ OK từng nửa gói (V38)"))
        hd["eventcapacity"] = cap_fw
        # ngưỡng: so dư trữ của chính V38 cùng chế độ gửi; nếu V38 bản thân lỗi Timer4 -> coi như V38 không đạt
        try:
            _, ev38 = lich_xung.compile_events(D1Profile(plan38["pts"], plan38["ticks"], plan38["blend"], tick))
            if cfg.get("gui_goi_dau"):
                hd38 = mo_phong_goi_dau(ev38, rtt=float(cfg["rtt_kiem_ms"]) / 1000.0, cap=cap_fw)
            else:
                hd38 = mo_phong_hang_doi(ev38, rtt=float(cfg["rtt_kiem_ms"]) / 1000.0, cap=cap_fw)
            hd["du_tru_v38_s"] = hd38["du_tru_s"]
        except ValueError:
            hd["du_tru_v38_s"] = -1.0
        # Ngưỡng tuyệt đối (hiệu chỉnh bằng giả lập Arduino mức byte: dư >= 50 ms ở RTT 8 ms -> DONE ở RTT 8 ms;
        # kế hoạch V38 gửi kiểu cũ CHỈ dư 46 ms -> giả lập dừng QUEUE ngay pha d ở RTT 2 ms).
        nguong = float(cfg["du_tru_hang_doi_ms"]) / 1000.0
        hd["nguong_s"] = nguong
        rep["hang_doi_com"] = hd
        if hd["du_tru_s"] < nguong:
            raise _LoiHangDoi(f"hàng đợi COM chỉ dư {hd['du_tru_s']*1000:.0f} ms (< {nguong*1000:.0f} ms) ở RTT {cfg['rtt_kiem_ms']} ms")
    if len(sp["ticks"]) > max_doan:
        raise ValueError(f"cần {len(sp['ticks'])} đoạn > {max_doan}")

    # Kế hoạch mới: giữ mọi trường V38, thay nhịp thời gian
    new = dict(plan38)
    ticks, blend = sp["ticks"], sp["blend"]
    t_knots = np.interp(kt, u, tt)          # thời điểm thật của từng nút
    T_new = float(tt[-1])
    d1_dts = np.diff(t_knots[1:-1])
    vel = sp["vel"]
    phase = [float(t_knots[1] + 0.0) + blend[0] / tick - 0.0, float(t_knots[-2] - t_knots[1]),
             float(T_new - t_knots[-2]) + blend[-1] / tick]
    # phase_times V38: d = content0 + blend0, d1 = content1, d2 = content2 + blend_last (content theo thời gian spline)
    phase[0] = float(t_knots[1] / sp["t_scale"]) + blend[0] / tick
    phase[1] = float((t_knots[-2] - t_knots[1]) / sp["t_scale"]) + float(dw_added_s)
    phase[2] = float((T_new - t_knots[-2]) / sp["t_scale"]) + blend[-1] / tick
    lim = np.maximum(np.abs(vel).max(0) / vJ, np.sqrt(np.abs(sp["acc"]).max(0) / aJ))
    new.update(
        pts=sp["units"] / sp["quantum"], ticks=ticks, delta=sp["delta"], blend=blend,
        phase_times=phase,
        d1_dt=float(np.median(d1_dts)) if len(d1_dts) else phase[1],
        d1_dt_mean=float(phase[1] / max(1, len(d1_dts))),
        d1_dt_min=round(float(np.min(d1_dts)), 5) if len(d1_dts) else 0.0,
        d1_dt_p50=round(float(np.median(d1_dts)), 5) if len(d1_dts) else 0.0,
        d1_dt_max=round(float(np.max(d1_dts)), 5) if len(d1_dts) else 0.0,
        d1_knot_dts=d1_dts,
        knot_times=t_knots / sp["t_scale"],
        v39_geom_knot_times=kt,
        v39_u=u, v39_t=tt / sp["t_scale"],
        timing_mode="V39_TOPP_SAME_GEOMETRY",
        limiting_joint=int(np.argmax(lim)) + 1,
        duration=(int(ticks.sum()) + int(blend[0]) + int(blend[-1])) / tick,
        vmax=np.abs(vel).max(0), amax=np.abs(sp["acc"]).max(0),
        synth_pps_peak=float(np.max(np.sum(np.abs(vel), axis=1))),
        interpolation="V39: cùng spline bậc 5 của V38, chia lại thời gian TOPP (V/A/J từng khớp, trần tốc độ trên giấy, tổng xung COM)",
    )
    J = _jerk(sp["acc"], ticks, tick)
    rep.update(
        T_v38=float(plan38["duration"]), T_v39=float(new["duration"]),
        doan_v38=int(len(plan38["ticks"])), doan_v39=int(len(ticks)),
        v_max_khop=[round(float(v), 1) for v in np.abs(vel).max(0)],
        a_max_khop=[round(float(v), 1) for v in np.abs(sp["acc"]).max(0)],
        j_max_khop=[round(float(v), 0) for v in J.max(0)],
        tong_xung_s_max=round(float(np.max(np.sum(np.abs(vel), axis=1))), 1),
        pha_s=[round(p, 2) for p in phase],
    )
    new["v39"] = rep
    return new, rep
