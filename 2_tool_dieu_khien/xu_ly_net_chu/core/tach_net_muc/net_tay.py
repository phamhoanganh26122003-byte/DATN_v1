"""Net viet theo TAY NGUOI trong video goc (thu tu net, chieu di, so lan nhac but).

Vi sao co file nay: `net_but_mau.json` lay tu anh minh hoa ve san, va bo chon ung vien V40 cham diem chu yeu theo IoU
nen mot so chu dung hinh nhung di sai chieu/thu tu so voi tay (G, R, I, U, O-rau, D-gach...). Voi cac chu co trong
`data/net_tay_video.json`, robot di dung duong nay; cac chu khac giu nguyen cach tinh cu.

Chi doi duong di tren giay. Do an (Z), goc nghieng, gioi han khop va moi cong an toan phia sau giu nguyen.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
from typing import Any, Dict, List, Optional

import numpy as np

FILE = Path(__file__).resolve().parents[2] / "data" / "net_tay_video.json"
PPM = 4.0
_CACHE: Dict[str, Any] = {}


def nap() -> Dict[str, Any]:
    if "d" not in _CACHE:
        try:
            raw = FILE.read_bytes()
            _CACHE["d"] = json.loads(raw.decode("utf-8"))
            _CACHE["sha"] = hashlib.sha256(raw).hexdigest()[:12]
        except Exception:
            _CACHE["d"], _CACHE["sha"] = {}, "KHONG_CO"
    return _CACHE["d"]


def ma_phien_ban() -> str:
    """Dua vao khoa cache cua chu: doi du lieu net tay thi cache tu tinh lai."""
    nap()
    return str(_CACHE["sha"])


def ma_muc(ink_mask: np.ndarray) -> str:
    return hashlib.sha256(np.packbits(np.asarray(ink_mask) > 0).tobytes()).hexdigest()[:16]


def lay_net(D: Dict[str, Any]) -> Optional[List[np.ndarray]]:
    """Cac net (mm tren giay) cua dung mau dang mo; None neu chu khong co net tay hoac vet muc da khac."""
    from .stroke_reference import letter_key
    if D.get("ink_mask") is None:
        return None
    muc = nap().get(letter_key(D) or "")
    if not muc or muc.get("muc_sha256") != ma_muc(D["ink_mask"]):
        return None
    return [np.asarray(q, float) for q in muc["strokes"]]


def duong_theo_tay(D: Dict[str, Any], cfg: Dict[str, Any], tinh, curves=None, method=None, ps_override=None) -> Optional[Dict[str, Any]]:
    """Dung quy dao tu net tay bang chinh bo tinh V41 (`tinh`); None -> dung cach cu."""
    polys = lay_net(D)
    if not polys:
        return None
    from scipy.ndimage import distance_transform_edt
    from ..ghep_va_sua_net.expressive_path import width_from_press
    from .skeleton_path import optimize_widths_knots
    muc = np.asarray(D["ink_mask"]) > 0
    dist = distance_transform_edt(muc)
    H, W = muc.shape
    # Cung moc voi expressive_path (co chu goc trong video); tran an toan 8 mm / B1 ap dung sau khi thu nho chu.
    r_max = 0.5 * float(width_from_press(np.array([float(cfg["max_press_mm"])]))[0])
    rad = []
    for P in polys:
        uv = np.clip(np.round(P * PPM).astype(int), [0, 0], [W - 1, H - 1])
        rad.append(np.clip(dist[uv[:, 1], uv[:, 0]] / PPM, 0.5, r_max))
    rad, _ = optimize_widths_knots(polys, rad, muc, PPM, ratio=1.0, knot_mm=1.5, max_step_px=4, max_expand_mm=5.0,
                                   max_expand_frac=0.8, r_max_mm=r_max, max_iter=40)
    runs = [dict(xy=P, r=r, r_inscribed=r, span=None, edges=[], run=i, reference_stroke=i + 1)
            for i, (P, r) in enumerate(zip(polys, rad))]
    c = dict(cfg, reference_strokes=False, _v40c_eval_runs=runs, _v40c_eval_ref_mode=True, _v40e_exact_width=True, _v40c_eval_z_cap=3.0,
             _v40c_eval_rep=dict(mode="NET_TAY_VIDEO", reg_ref_paper=[P.tolist() for P in polys]))
    tr = tinh(D, c, curves=curves, method=method, ps_override=ps_override)
    n = int(np.sum(np.diff(np.r_[0, np.asarray(tr["on"], bool).astype(int)]) == 1))
    if n != len(polys):   # khong dung so net -> khong nhan
        return None
    return tr
