"""Ghep chu trong bo nho tu ma xu_ly_anh V42.4 va giai IK bang dh_nghich.py cua giao_dien.

Nguyen tac:
- Chi doc/import tu xu_ly_anh/GOI_THU_PHAP_V42_4_20261213 va giao_dien_dieu_khien_stm32.
- KHONG ghi Excel ra dia trong luong tao_quy_dao (chan write_v21_excel bang adapter trong RAM).
- KHONG giam goc nghieng (luon giu k = 1.0, small_tilt_keep = 1.0, medium_tilt_keep = 1.0,
  small_tilt_vertical_bias = 0.0, small_axis_smooth_mm = 0.0) va KHONG noi nguong an toan.
- KHONG gioi han A4/A3: kho giay la tuy chon; kiem tra tam voi robot + IK.
"""
from __future__ import annotations

from collections import OrderedDict
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import sys
import tempfile
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

from .dinh_thoi_v425 import ap_dung_dinh_thoi_quydao, tach_che_do_va_w_ref
from .quy_dao import QuyDao
from .ti_le_chu_viet import lay_che_do_ti_le_chu_viet_mac_dinh, tao_quy_dao_ti_le_chu_viet

REPO_ROOT = Path(__file__).resolve().parents[2]
TOOL_ROOT = Path(__file__).resolve().parents[1]
TOOL_CACHE_DIR = TOOL_ROOT / ".cache_chu"
XU_LY_ANH_V424_ROOT = REPO_ROOT / "xu_ly_anh" / "GOI_THU_PHAP_V42_4_20261213" / "HE_THONG" / "CHUONG_TRINH"
XU_LY_ANH_V425_ROOT = TOOL_ROOT / "xu_ly_anh_v425"
MAC_DINH_PHIEN_BAN_XLA = "V42.5"
ROBOT_V22_DIR = REPO_ROOT / "xu_ly_anh" / "GOI_THU_PHAP_V42_4_20261213" / "HE_THONG" / "ROBOT_V2_2"
GIAO_DIEN_ROOT = REPO_ROOT / "giao_dien_dieu_khien_stm32"


def _chuan_hoa_phien_ban(phien_ban: Optional[str] = None) -> str:
    raw = str(phien_ban or os.environ.get("TOOL_TICH_HOP_XLA_VERSION") or MAC_DINH_PHIEN_BAN_XLA).strip().upper()
    if raw in ("V42.4", "V42_4", "42.4"):
        return "V42.4"
    if raw in ("V42.5", "V42_5", "42.5"):
        return "V42.5"
    raise ValueError(f"Phien ban xu_ly_anh khong hop le: {phien_ban!r} (chi ho tro 'V42.4' hoac 'V42.5')")


def lay_phien_ban_xla_mac_dinh() -> str:
    return _chuan_hoa_phien_ban(None)


def _root_cho_phien_ban(phien_ban: str) -> Path:
    ver = _chuan_hoa_phien_ban(phien_ban)
    return XU_LY_ANH_V425_ROOT if ver == "V42.5" else XU_LY_ANH_V424_ROOT


XU_LY_ANH_ROOT = _root_cho_phien_ban(lay_phien_ban_xla_mac_dinh())

_COMPOSE_LOCK = threading.RLock()
_XLA_CACHE: Dict[str, Dict[str, Any]] = {}
_XLA_LOADED_VER: Optional[str] = None
_GD_IK_CACHE: Optional[Tuple[Any, Any]] = None
_SHA1_CACHE: Dict[str, Dict[str, Any]] = {}

_SHA1_TARGETS = [
    "core/robot_compose.py",
    "core/robot_d1_export.py",
    "core/expressive_path.py",
    "core/v42_noi_thang.py",
    "core/v42_diem_sach.py",
    "core/v21_plan.py",
    "core/accuracy_audit.py",
    "configs/tool_config.json",
]


def _load_xu_ly_anh_modules(phien_ban: Optional[str] = None) -> Dict[str, Any]:
    """Import cac module V42.4 hoac V42.5 tu xu_ly_anh ma khong tao __pycache__."""
    global _XLA_LOADED_VER
    ver = _chuan_hoa_phien_ban(phien_ban)
    xla_root = _root_cho_phien_ban(ver)
    if ver in _XLA_CACHE and _XLA_LOADED_VER == ver:
        return _XLA_CACHE[ver]
    if not xla_root.is_dir():
        raise FileNotFoundError(f"Khong tim thay thu muc xu_ly_anh {ver}: {xla_root}")
    old_dwb = sys.dont_write_bytecode
    sys.dont_write_bytecode = True
    xla_str = str(xla_root)
    other_str = str(XU_LY_ANH_V424_ROOT if ver == "V42.5" else XU_LY_ANH_V425_ROOT)
    try:
        while other_str in sys.path:
            sys.path.remove(other_str)
        if xla_str not in sys.path:
            sys.path.insert(0, xla_str)
        existing_core = sys.modules.get("core")
        core_file = str(getattr(existing_core, "__file__", "") or "") if existing_core is not None else ""
        if existing_core is not None and (xla_str not in core_file or (_XLA_LOADED_VER is not None and _XLA_LOADED_VER != ver)):
            for k in [name for name in list(sys.modules) if name == "core" or name.startswith("core.")]:
                sys.modules.pop(k, None)
        import core.accuracy_audit as accuracy_audit  # type: ignore
        import core.d1_preview as d1_preview  # type: ignore
        import core.nib_view as nib_view  # type: ignore
        import core.robot_compose as robot_compose  # type: ignore
        import core.robot_d1_export as robot_d1_export  # type: ignore
        import core.v21_plan as v21_plan  # type: ignore

        mods = {
            "robot_compose": robot_compose,
            "robot_d1_export": robot_d1_export,
            "d1_preview": d1_preview,
            "nib_view": nib_view,
            "accuracy_audit": accuracy_audit,
            "v21_plan": v21_plan,
        }
        _XLA_CACHE[ver] = mods
        _XLA_LOADED_VER = ver
        return mods
    finally:
        sys.dont_write_bytecode = old_dwb


def _load_giao_dien_ik() -> Tuple[Any, Any]:
    """Nap thong_so_robot.py va dh_nghich.py cua giao_dien_dieu_khien_stm32 duoi namespace co lap."""
    global _GD_IK_CACHE
    if _GD_IK_CACHE is not None:
        return _GD_IK_CACHE
    mod_dir = GIAO_DIEN_ROOT / "modules"
    ts_path = mod_dir / "thong_so_robot.py"
    ik_path = mod_dir / "dh_nghich.py"
    if not ts_path.is_file() or not ik_path.is_file():
        raise FileNotFoundError(f"Khong tim thay dh_nghich.py / thong_so_robot.py trong {mod_dir}")
    old_dwb = sys.dont_write_bytecode
    sys.dont_write_bytecode = True
    try:
        import types

        pkg_name = "_ag_giao_dien_modules"
        if pkg_name not in sys.modules:
            pkg = types.ModuleType(pkg_name)
            pkg.__path__ = [str(mod_dir)]
            sys.modules[pkg_name] = pkg

        ts_spec = importlib.util.spec_from_file_location(f"{pkg_name}.thong_so_robot", str(ts_path))
        assert ts_spec is not None and ts_spec.loader is not None
        ts_mod = importlib.util.module_from_spec(ts_spec)
        sys.modules[f"{pkg_name}.thong_so_robot"] = ts_mod
        ts_spec.loader.exec_module(ts_mod)

        ik_spec = importlib.util.spec_from_file_location(f"{pkg_name}.dh_nghich", str(ik_path))
        assert ik_spec is not None and ik_spec.loader is not None
        ik_mod = importlib.util.module_from_spec(ik_spec)
        sys.modules[f"{pkg_name}.dh_nghich"] = ik_mod
        ik_spec.loader.exec_module(ik_mod)

        # Xac nhan dung bang DH cua bang dieu khien STM32 (d6 = 136 mm)
        assert tuple(ts_mod.A_MM) == (55.0, 320.0, 0.0, 0.0, 0.0, 0.0), f"A_MM khong khop: {ts_mod.A_MM}"
        assert tuple(ts_mod.D_MM) == (130.0, 0.0, 0.0, 360.0, 0.0, 136.0), f"D_MM khong khop: {ts_mod.D_MM}"

        _GD_IK_CACHE = (ik_mod, ts_mod)
        return _GD_IK_CACHE
    finally:
        sys.dont_write_bytecode = old_dwb


def _tinh_sha1_xu_ly_anh(phien_ban: Optional[str] = None) -> Dict[str, Any]:
    """Tinh SHA-1 cac file loi cua xu_ly_anh (co cache RAM theo phien ban)."""
    ver = _chuan_hoa_phien_ban(phien_ban)
    if ver in _SHA1_CACHE:
        return dict(_SHA1_CACHE[ver])
    xla_root = _root_cho_phien_ban(ver)
    files: Dict[str, str] = {}
    h_all = hashlib.sha1()
    for rel in _SHA1_TARGETS:
        p = xla_root / rel
        if p.is_file():
            digest = hashlib.sha1(p.read_bytes()).hexdigest()
            files[rel] = digest
            h_all.update(f"{rel}:{digest}\n".encode("utf-8"))
    _SHA1_CACHE[ver] = {
        "tong_hop": h_all.hexdigest(),
        "files": files,
    }
    return dict(_SHA1_CACHE[ver])


def _doc_tool_config_v424(phien_ban: Optional[str] = None) -> Dict[str, Any]:
    xla_root = _root_cho_phien_ban(_chuan_hoa_phien_ban(phien_ban))
    cfg_path = xla_root / "configs" / "tool_config.json"
    if not cfg_path.is_file():
        return {}
    raw = json.loads(cfg_path.read_text(encoding="utf-8"))
    return dict(raw.get("robot_d1_export") or {})


def _kiem_tra_khoa_goc_va_an_toan(cfg_user: Optional[Dict[str, Any]]) -> None:
    if not cfg_user:
        return
    if cfg_user.get("lock_true_video_angle") is False:
        raise ValueError("CAM tat lock_true_video_angle (phai giu goc video that k = 1.0)")
    for key in ("small_tilt_keep", "medium_tilt_keep"):
        if key in cfg_user and abs(float(cfg_user[key]) - 1.0) > 1e-9:
            raise ValueError(f"CAM giam goc nghieng ({key}={cfg_user[key]}, bat buoc = 1.0)")
    for key in ("small_tilt_vertical_bias", "small_axis_smooth_mm"):
        if key in cfg_user and abs(float(cfg_user[key])) > 1e-9:
            raise ValueError(f"CAM thay doi {key}={cfg_user[key]} (bat buoc = 0.0)")
    if "max_tilt_deg" in cfg_user and float(cfg_user["max_tilt_deg"]) > 45.0 + 1e-9:
        raise ValueError(f"CAM noi nguong nghieng max_tilt_deg={cfg_user['max_tilt_deg']} > 45.0 do")
    if "z_press_cap_mm" in cfg_user and float(cfg_user["z_press_cap_mm"]) > 8.0 + 1e-9:
        raise ValueError(f"CAM noi nguong an but z_press_cap_mm={cfg_user['z_press_cap_mm']} > 8.0 mm")


def _chuan_hoa_vi_tri_giay(
    vi_tri_giay: Any,
    cfg_eff: Dict[str, Any],
    lay_eff: Dict[str, Any],
) -> Tuple[Dict[str, Any], Dict[str, Any]]:
    """Anh xa tham so vi_tri_giay (None / list / dict) sang cfg + layout cho robot_compose."""
    cfg_out = dict(cfg_eff)
    lay_out = dict(lay_eff)
    unlimited_sheet = False

    if vi_tri_giay is None:
        return cfg_out, lay_out

    if isinstance(vi_tri_giay, (list, tuple, np.ndarray)):
        vals = [float(v) for v in vi_tri_giay]
        if len(vals) >= 2:
            cfg_out["letter_center_robot_mm"] = [vals[0], vals[1]]
        if len(vals) >= 3:
            cfg_out["paper_z_robot_mm"] = vals[2]
        return cfg_out, lay_out

    if not isinstance(vi_tri_giay, dict):
        raise ValueError(f"vi_tri_giay khong hop le: {type(vi_tri_giay).__name__}")

    vt = dict(vi_tri_giay)
    if "tam_xy_mm" in vt:
        xy = vt["tam_xy_mm"]
        cfg_out["letter_center_robot_mm"] = [float(xy[0]), float(xy[1])]
    elif "letter_center_robot_mm" in vt:
        xy = vt["letter_center_robot_mm"]
        cfg_out["letter_center_robot_mm"] = [float(xy[0]), float(xy[1])]
    elif "x_mm" in vt or "y_mm" in vt:
        cur_xy = list(cfg_out.get("letter_center_robot_mm", [400.0, 0.0]))
        cfg_out["letter_center_robot_mm"] = [
            float(vt.get("x_mm", cur_xy[0])),
            float(vt.get("y_mm", cur_xy[1])),
        ]

    for k_src, k_dst in (
        ("z_mm", "paper_z_robot_mm"),
        ("paper_z_robot_mm", "paper_z_robot_mm"),
        ("yaw_deg", "paper_yaw_deg"),
        ("paper_yaw_deg", "paper_yaw_deg"),
        ("z_offset_mm", "z_offset_mm"),
    ):
        if k_src in vt and vt[k_src] is not None:
            cfg_out[k_dst] = float(vt[k_src])

    if "paper_plane" in vt and isinstance(vt["paper_plane"], dict):
        cfg_out["paper_plane"] = dict(vt["paper_plane"])

    sheet_val = vt.get("kho_giay", vt.get("sheet", None))
    if sheet_val is not None:
        if sheet_val is False or str(sheet_val).strip().upper() in ("KHONG", "NONE", "UNLIMITED", "FREE", ""):
            unlimited_sheet = True
            lay_out["wrap"] = False
            lay_out["fit_to_sheet"] = False
            cfg_out["strict_sheet_bounds"] = False
        else:
            lay_out["sheet"] = str(sheet_val).upper()

    if "huong_giay" in vt and vt["huong_giay"] is not None:
        lay_out["sheet_orientation"] = str(vt["huong_giay"])
    elif "sheet_orientation" in vt and vt["sheet_orientation"] is not None:
        lay_out["sheet_orientation"] = str(vt["sheet_orientation"])

    if "le_mm" in vt and vt["le_mm"] is not None:
        lay_out["margin_mm"] = float(vt["le_mm"])
    elif "margin_mm" in vt and vt["margin_mm"] is not None:
        lay_out["margin_mm"] = float(vt["margin_mm"])

    if "chieu_rong_dong_mm" in vt and vt["chieu_rong_dong_mm"] is not None:
        lay_out["max_line_mm"] = float(vt["chieu_rong_dong_mm"])
    elif "max_line_mm" in vt and vt["max_line_mm"] is not None:
        lay_out["max_line_mm"] = float(vt["max_line_mm"])

    if "tu_xuong_dong" in vt and vt["tu_xuong_dong"] is not None:
        lay_out["wrap"] = bool(vt["tu_xuong_dong"])
    elif "wrap" in vt and vt["wrap"] is not None:
        lay_out["wrap"] = bool(vt["wrap"])

    if "fit_to_sheet" in vt and vt["fit_to_sheet"] is not None:
        lay_out["fit_to_sheet"] = bool(vt["fit_to_sheet"])

    if unlimited_sheet:
        lay_out["wrap"] = False
        lay_out["fit_to_sheet"] = False

    return cfg_out, lay_out


def _ghep_cac_phan(
    captured_parts: "OrderedDict[str, np.ndarray]",
    man: Dict[str, Any],
) -> Tuple[np.ndarray, List[Dict[str, Any]]]:
    """Noi cac phan (neu bai bi chia >1 file) thanh mot mang lien tuc (N, 7) va luu metadata."""
    if not captured_parts:
        raise RuntimeError("robot_compose.compose_text khong tra ve du lieu quy dao nao")

    # Uu tien thu tu theo man["parts"] neu co nhieu phan
    man_parts = man.get("parts") or []
    ordered_items: List[Tuple[str, np.ndarray, Optional[float]]] = []
    if len(man_parts) == len(captured_parts) and len(man_parts) > 0:
        for pm in man_parts:
            fname = str(pm.get("file", ""))
            if fname in captured_parts:
                ordered_items.append((fname, captured_parts[fname], pm.get("step_mm")))
    if not ordered_items:
        d1_def = (man.get("robot") or {}).get("d1_step_mm")
        for fname, arr in captured_parts.items():
            ordered_items.append((fname, arr, d1_def))

    chunks: List[np.ndarray] = []
    parts_meta: List[Dict[str, Any]] = []
    cursor = 0
    for idx_p, (fname, raw_arr, step_mm) in enumerate(ordered_items):
        arr = np.asarray(raw_arr, dtype=np.float64).copy()
        if arr.ndim != 2 or arr.shape[1] < 7 or len(arr) < 2:
            raise ValueError(f"Phan '{fname}' co shape khong hop le: {arr.shape}")
        n_raw = int(len(arr))
        if idx_p == 0:
            t_off = 0.0
            handoff_dedup = False
            chunk = arr[:, :7]
        else:
            prev_last = chunks[-1][-1]
            # Neu dong dau cua phan sau trung chinh xac voi dong cuoi phan truoc (handoff +45 mm), loai trung
            same_pose = bool(np.allclose(arr[0, :6], prev_last[:6], atol=1e-9, rtol=0.0))
            t_off = float(prev_last[6]) - float(arr[0, 6])
            if same_pose:
                handoff_dedup = True
                chunk = arr[1:, :7].copy()
            else:
                handoff_dedup = False
                t_off += max(float(arr[1, 6] - arr[0, 6]), 0.01)
                chunk = arr[:, :7].copy()
            chunk[:, 6] += t_off
        start_idx = cursor
        cursor += int(len(chunk))
        chunks.append(chunk)
        parts_meta.append(
            {
                "part": idx_p + 1,
                "file": fname,
                "step_mm": float(step_mm) if step_mm is not None else None,
                "raw_rows": n_raw,
                "start_idx": start_idx,
                "end_idx": cursor,
                "handoff_dedup": handoff_dedup,
                "t_offset_s": float(t_off),
            }
        )

    merged = np.vstack(chunks) if len(chunks) > 1 else chunks[0]
    return merged, parts_meta


def tao_quy_dao(
    chuoi: str,
    co_chu_mm: float = 40.0,
    khoang_chu: float = 8.0,
    khoang_dong: float = 15.0,
    vi_tri_giay: Optional[Any] = None,
    cfg: Optional[Dict[str, Any]] = None,
) -> QuyDao:
    """Tao QuyDao trong bo nho tu chuoi ky tu, co chu (mm), khoang chu/dong va vi tri giay.

    Goi dung logic V42.4 cua xu_ly_anh/robot_compose.compose_text nhung khong ghi Excel ra dia,
    roi giai IK bang dh_nghich.py cua giao_dien_dieu_khien_stm32.
    """
    t0 = time.perf_counter()
    if not isinstance(chuoi, str) or not chuoi.strip():
        raise ValueError("chuoi ky tu khong duoc rong")
    if float(co_chu_mm) < 0.0:
        raise ValueError(f"co_chu_mm phai >= 0, nhan {co_chu_mm}")
    _kiem_tra_khoa_goc_va_an_toan(cfg)

    phien_ban = _chuan_hoa_phien_ban((cfg or {}).get("phien_ban_xu_ly_anh"))
    if lay_che_do_ti_le_chu_viet_mac_dinh(cfg):
        return tao_quy_dao_ti_le_chu_viet(
            chuoi,
            co_chu_mm=float(co_chu_mm),
            khoang_chu=khoang_chu,
            khoang_dong=khoang_dong,
            vi_tri_giay=vi_tri_giay,
            cfg=cfg,
            tao_quy_dao_fn=tao_quy_dao,
        )
    che_do_retime, hybrid_w_ref = tach_che_do_va_w_ref(
        (cfg or {}).get("che_do_dinh_thoi_v425"),
        (cfg or {}).get("hybrid_w_ref_step_per_s"),
    )
    xla_root = _root_cho_phien_ban(phien_ban)
    mods = _load_xu_ly_anh_modules(phien_ban)
    rc = mods["robot_compose"]
    rde = mods["robot_d1_export"]
    d1p = mods["d1_preview"]
    nv = mods["nib_view"]
    aa = mods["accuracy_audit"]
    vp = mods["v21_plan"]
    ik_mod, ts_mod = _load_giao_dien_ik()

    # Dung cau hinh chuan tu tool_config.json + DEFAULTS; cache dia co lap trong TOOL_TICH_HOP/.cache_chu
    use_tool_cache = bool(cfg.get("tool_disk_cache", True)) if cfg else True
    cfg_eff: Dict[str, Any] = dict(rde.DEFAULTS)
    cfg_eff.update(_doc_tool_config_v424(phien_ban))
    if cfg:
        cfg_eff.update(cfg)
    cfg_eff.pop("che_do_dinh_thoi_v425", None)
    cfg_eff.pop("hybrid_w_ref_step_per_s", None)
    cfg_eff.pop("ti_le_chu_viet", None)
    cfg_eff.pop("he_so_rong", None)
    cfg_eff.pop("khoang_chu_mm", None)
    cfg_eff.pop("khoang_tu_mm", None)
    cfg_eff.pop("khoang_dong_mm", None)
    cfg_eff.pop("khe_ho_ky_tu_u", None)
    cfg_eff.pop("khoang_cach_tu_u", None)
    cfg_eff.pop("khoang_cach_dong_u", None)
    cfg_eff.update(
        v21_dir=str(ROBOT_V22_DIR),
        planner_dir=str(ROBOT_V22_DIR),
        letter_data_root=str(XU_LY_ANH_V424_ROOT),
        letter_disk_cache=use_tool_cache,
        lock_true_video_angle=True,
        small_tilt_keep=1.0,
        medium_tilt_keep=1.0,
        small_tilt_vertical_bias=0.0,
        small_axis_smooth_mm=0.0,
    )

    lay_eff: Dict[str, Any] = dict(rc.LAYOUT_DEFAULTS)
    for k in ("sheet", "sheet_orientation", "margin_mm"):
        if k in cfg_eff:
            lay_eff[k] = cfg_eff[k]
    lay_eff["letter_height_mm"] = float(co_chu_mm)
    lay_eff["gap_mm"] = float(khoang_chu)
    lay_eff["line_gap_mm"] = float(khoang_dong)

    cfg_eff, lay_eff = _chuan_hoa_vi_tri_giay(vi_tri_giay, cfg_eff, lay_eff)
    cfg_eff["compose_letter_height_mm"] = float(co_chu_mm)
    cfg_eff["compose_gap_mm"] = float(khoang_chu)
    cfg_eff["compose_line_gap_mm"] = float(khoang_dong)

    captured_parts: "OrderedDict[str, np.ndarray]" = OrderedDict()

    def _capture_excel(path, data, notes=None, feasibility_rows=None):
        p = Path(path)
        captured_parts[p.name] = np.asarray(data, dtype=np.float64).copy()
        return p

    def _tool_disk_cache_paths(tool_root: Path, rd: Path, cfg_sig: str) -> Tuple[Path, Path]:
        key = hashlib.sha256(
            f"{rc._DISK_CACHE_VERSION}|{rc._run_files_sig(rd)}|{cfg_sig}".encode("utf-8")
        ).hexdigest()[:24]
        return TOOL_CACHE_DIR / f"letter_{key}.npz", TOOL_CACHE_DIR / f"letter_{key}.json"

    with _COMPOSE_LOCK:
        old_write = rc.write_v21_excel
        old_guide = rc._write_run_guide
        old_disk_cache_paths = rc._disk_cache_paths
        old_preview = d1p.composed_preview
        old_render_sim = rc.render_simulation
        old_render_nib = nv.render_nib
        old_b3x = aa.evaluate_b3x_vs_processed_angle
        old_b345 = aa.evaluate_b3_b4_b5_vs_video
        old_dwb = sys.dont_write_bytecode
        sys.dont_write_bytecode = True
        try:
            rc.write_v21_excel = _capture_excel
            rc._write_run_guide = lambda *a, **kw: None
            rc._disk_cache_paths = _tool_disk_cache_paths
            d1p.composed_preview = lambda *a, **kw: (None, None, {})
            rc.render_simulation = lambda *a, **kw: {}
            nv.render_nib = lambda *a, **kw: {}
            aa.evaluate_b3x_vs_processed_angle = lambda *a, **kw: {"status": "SKIPPED_IN_MEMORY"}
            aa.evaluate_b3_b4_b5_vs_video = lambda *a, **kw: {"status": "SKIPPED_IN_MEMORY"}
            # Tranh loi aliasing _PLAN_CACHE (k_t4 khi check_timer4=False) giua cac lan goi lien tiep
            vp._PLAN_CACHE.clear()

            v22_ik_error: Optional[str] = None
            with tempfile.TemporaryDirectory(prefix="ag_quydao_") as tmp_dir:
                try:
                    man = rc.compose_text(
                        tool_root=xla_root,
                        text=chuoi,
                        mode="EXPRESSIVE",
                        config=cfg_eff,
                        layout=lay_eff,
                        out_dir=Path(tmp_dir),
                        check_ik=True,
                    )
                except RuntimeError as exc:
                    msg_err = str(exc)
                    if "VƯỢT TẦM VỚI ROBOT" not in msg_err and "LOI_IK" not in msg_err:
                        raise
                    v22_ik_error = msg_err
                    captured_parts.clear()
                    man = rc.compose_text(
                        tool_root=xla_root,
                        text=chuoi,
                        mode="EXPRESSIVE",
                        config=cfg_eff,
                        layout=lay_eff,
                        out_dir=Path(tmp_dir),
                        check_ik=False,
                    )
        finally:
            rc.write_v21_excel = old_write
            rc._write_run_guide = old_guide
            rc._disk_cache_paths = old_disk_cache_paths
            d1p.composed_preview = old_preview
            rc.render_simulation = old_render_sim
            nv.render_nib = old_render_nib
            aa.evaluate_b3x_vs_processed_angle = old_b3x
            aa.evaluate_b3_b4_b5_vs_video = old_b345
            sys.dont_write_bytecode = old_dwb

    merged, parts_meta = _ghep_cac_phan(captured_parts, man)
    xyz_mm = merged[:, :3]
    rpy_deg = merged[:, 3:6]
    t_s = merged[:, 6]

    # Xac dinh but_xuong theo dung quy uoc mat giay cua robot_d1_export / robot_compose
    cfg_used = dict(man.get("config") or cfg_eff)
    z_surf = rde.paper_plane_z_at(xyz_mm[:, 0], xyz_mm[:, 1], cfg_used) + rde.effective_z_offset_mm(cfg_used)
    but_xuong = xyz_mm[:, 2] < (z_surf - 0.01)

    # Kiem tra tam voi hinh hoc & giai IK bang dh_nghich.py cua giao_dien_dieu_khien_stm32
    r_xy = np.hypot(xyz_mm[:, 0], xyz_mm[:, 1])
    r_3d = np.linalg.norm(xyz_mm, axis=1)
    tam_voi = {
        "r_xy_max_mm": round(float(r_xy.max()), 3),
        "r_3d_max_mm": round(float(r_3d.max()), 3),
        "r_tcp_max_gioi_han_mm": round(float(ts_mod.R_TCP_MAX_MM), 3),
        "z_min_mm": round(float(xyz_mm[:, 2].min()), 3),
        "z_max_mm": round(float(xyz_mm[:, 2].max()), 3),
        "z_gioi_han_mm": [round(float(ts_mod.Z_TCP_MIN_MM), 3), round(float(ts_mod.Z_TCP_MAX_MM), 3)],
        "trong_tam_voi_hinh_hoc": bool(
            float(r_3d.max()) <= float(ts_mod.R_TCP_MAX_MM) + 1e-6
            and float(xyz_mm[:, 2].min()) >= float(ts_mod.Z_TCP_MIN_MM) - 1e-6
            and float(xyz_mm[:, 2].max()) <= float(ts_mod.Z_TCP_MAX_MM) + 1e-6
        ),
    }

    q0_rad = np.radians([float(s) for s in ik_mod.Q0_MAC_DINH.split(",")])
    Rs = ik_mod.rpy_sang_R_nhieu(np.radians(rpy_deg))
    Q_rad, loi_ik, nhay_ik = ik_mod.ik_lien_tuc(Rs, xyz_mm, q0_rad)

    if not loi_ik:
        q_deg: Optional[np.ndarray] = np.degrees(Q_rad)
        q_range_deg = [
            [round(float(q_deg[:, j].min()), 3), round(float(q_deg[:, j].max()), 3)]
            for j in range(6)
        ]
    else:
        q_deg = None
        q_range_deg = None

    failed_points = [
        {
            "index": int(k),
            "row_excel_1based": int(k) + 2,
            "xyz_mm": [round(float(v), 3) for v in xyz_mm[int(k)]],
            "rpy_deg": [round(float(v), 3) for v in rpy_deg[int(k)]],
            "reason": str(reason),
        }
        for k, reason in loi_ik[:50]
    ]
    branch_jumps = [
        {
            "index": int(k),
            "joint": int(j) + 1,
            "from_deg": round(float(np.degrees(a)), 3),
            "to_deg": round(float(np.degrees(b)), 3),
        }
        for k, j, a, b, *_ in nhay_ik[:50]
    ]
    ik_status = "IK_OK" if (not loi_ik and not nhay_ik) else ("IK_FAILED" if loi_ik else "IK_BRANCH_JUMP")
    ik_info = {
        "ok": len(loi_ik) == 0,
        "status": ik_status,
        "failed_count": int(len(loi_ik)),
        "failed_points": failed_points,
        "jump_count": int(len(nhay_ik)),
        "branch_jumps": branch_jumps,
        "q_range_deg": q_range_deg,
        "dh": {
            "source": "giao_dien_dieu_khien_stm32/modules/thong_so_robot.py",
            "a_mm": list(ts_mod.A_MM),
            "d_mm": list(ts_mod.D_MM),
            "alpha_deg": list(ts_mod.ALPHA_DO),
            "q_min_deg": list(ts_mod.Q_MIN_DO),
            "q_max_deg": list(ts_mod.Q_MAX_DO),
        },
    }

    robot_info = man.get("robot") or {}
    feas = robot_info.get("feasibility") or {}
    b1_rep = feas.get("accuracy_b1") or {}
    ffz_rep = feas.get("full_file_z_min") or {}

    elapsed_s = round(time.perf_counter() - t0, 4)
    meta = {
        "chuoi": chuoi,
        "co_chu_mm": float(co_chu_mm),
        "khoang_chu_mm": float(khoang_chu),
        "khoang_dong_mm": float(khoang_dong),
        "vi_tri_giay": {
            "letter_center_robot_mm": list(cfg_used.get("letter_center_robot_mm", [400.0, 0.0])),
            "paper_z_robot_mm": float(cfg_used.get("paper_z_robot_mm", 0.0)),
            "paper_yaw_deg": float(cfg_used.get("paper_yaw_deg", 0.0)),
            "z_offset_mm": float(cfg_used.get("z_offset_mm", 0.0)),
            "sheet": (man.get("layout") or {}).get("sheet"),
            "sheet_orientation": (man.get("layout") or {}).get("sheet_orientation"),
            "wrap": bool((man.get("layout") or {}).get("wrap", True)),
            "fit_to_sheet": bool((man.get("layout") or {}).get("fit_to_sheet", True)),
        },
        "phien_ban_xu_ly_anh": phien_ban,
        "cfg": cfg_used,
        "layout": man.get("layout"),
        "layout_summary": man.get("layout_summary"),
        "sheet": man.get("sheet"),
        "sha1_xu_ly_anh": _tinh_sha1_xu_ly_anh(phien_ban),
        "d1_step_mm": float(robot_info.get("d1_step_mm", cfg_used.get("d1_step_mm", 3.0))),
        "parts": parts_meta,
        "ik": ik_info,
        "tam_voi_robot": tam_voi,
        "thoi_gian_tao_s": elapsed_s,
        "compose_summary": {
            "planner_name": robot_info.get("planner_name"),
            "feasibility_status": feas.get("status"),
            "b1_z_max_mm": (b1_rep.get("z_mm") or {}).get("max") if isinstance(b1_rep, dict) else None,
            "full_file_z_min_mm": ffz_rep.get("z_min_full_mm") if isinstance(ffz_rep, dict) else None,
            "split_status": (robot_info.get("split_plan") or {}).get("status"),
            "text_size_mm": man.get("text_size_mm"),
            "v22_ik_error": v22_ik_error,
        },
    }

    qd = QuyDao(
        t_s=t_s,
        xyz_mm=xyz_mm,
        rpy_deg=rpy_deg,
        but_xuong=but_xuong,
        q_deg=q_deg,
        meta=meta,
    )
    qd.validate(check_consecutive_xyz=True, check_joint_limits=(q_deg is not None))
    if phien_ban == "V42.5" and che_do_retime != "tat":
        qd_ref = None
        if che_do_retime == "mapped_V424_time_by_arc":
            cfg_ref = dict(cfg or {})
            cfg_ref["phien_ban_xu_ly_anh"] = "V42.4"
            cfg_ref["che_do_dinh_thoi_v425"] = "tat"
            qd_ref = tao_quy_dao(
                chuoi,
                co_chu_mm=co_chu_mm,
                khoang_chu=khoang_chu,
                khoang_dong=khoang_dong,
                vi_tri_giay=vi_tri_giay,
                cfg=cfg_ref,
            )
        qd = ap_dung_dinh_thoi_quydao(
            qd,
            che_do=che_do_retime,
            ref_qd=qd_ref,
            hybrid_w_ref_step_per_s=hybrid_w_ref,
        )
    return qd


__all__ = ["tao_quy_dao"]
