"""Cache dùng chung cho pytest lưu tại .cache_test/, tự vô hiệu hóa khi mã nguồn hoặc cấu hình đổi theo SHA-256."""
from __future__ import annotations

import copy
import hashlib
import inspect
import json
import os
from pathlib import Path
import pickle
import shutil
import sys
import threading
from typing import Any, Callable, Dict, Optional

import numpy as np

TOOL_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = TOOL_ROOT.parent
CACHE_ROOT = TOOL_ROOT / ".cache_test"

_BYPASS_STATE = threading.local()
_MEM_CACHE: Dict[str, Any] = {}
_MEM_CACHE_BYTES = 0
_MEM_MAX_BYTES = 256 * 1024 * 1024
_DISK_MAX_ENTRY_BYTES = 48 * 1024 * 1024
_INSTALLED = False
_SOURCE_SIG: Optional[str] = None
_ACTIVE_DIR: Optional[Path] = None


def _bypass_depth() -> int:
    return int(getattr(_BYPASS_STATE, "depth", 0))


def _push_bypass() -> None:
    _BYPASS_STATE.depth = _bypass_depth() + 1


def _pop_bypass() -> None:
    _BYPASS_STATE.depth = max(0, _bypass_depth() - 1)


def _iter_source_files() -> list[Path]:
    files: list[Path] = []
    app_py = TOOL_ROOT / "app.py"
    if app_py.is_file():
        files.append(app_py)

    roots_exts = [
        (TOOL_ROOT / "tich_hop", {".py", ".json", ".c"}),
        (TOOL_ROOT / "xu_ly_anh_v425", {".py", ".json"}),
        (TOOL_ROOT / "configs", {".json"}),
        (TOOL_ROOT / "nguon_v461", {".py", ".json"}),
        (TOOL_ROOT / "firmware_stm32_lqr_lqg" / "host_test", {".c", ".h", ".py"}),
        (TOOL_ROOT / "firmware_stm32_lqr_lqg" / "Core" / "Inc", {".h"}),
        (REPO_ROOT / "xu_ly_anh" / "GOI_THU_PHAP_V42_4_20261213" / "HE_THONG" / "CHUONG_TRINH" / "core", {".py"}),
        (REPO_ROOT / "xu_ly_anh" / "GOI_THU_PHAP_V42_4_20261213" / "HE_THONG" / "CHUONG_TRINH" / "configs", {".json"}),
        (REPO_ROOT / "giao_dien_dieu_khien_stm32" / "modules", {".py"}),
    ]
    for base, exts in roots_exts:
        if not base.is_dir():
            continue
        for p in sorted(base.rglob("*")):
            if "__pycache__" in p.parts:
                continue
            if p.is_file() and p.suffix.lower() in exts:
                files.append(p)

    results_dir = TOOL_ROOT / "results"
    if results_dir.is_dir():
        for p in sorted(results_dir.glob("*.h")):
            if p.is_file():
                files.append(p)
        for sub in ("host_build", "codex_tang_toc_20261215"):
            sub_dir = results_dir / sub
            if sub_dir.is_dir():
                for p in sorted(sub_dir.glob("*.dll")):
                    if p.is_file():
                        files.append(p)
    return files


def get_source_signature() -> str:
    global _SOURCE_SIG
    if _SOURCE_SIG is not None:
        return _SOURCE_SIG
    h = hashlib.sha256()
    for p in _iter_source_files():
        try:
            rel = str(p.relative_to(REPO_ROOT)).replace("\\", "/")
        except ValueError:
            rel = str(p)
        data = p.read_bytes()
        h.update(rel.encode("utf-8"))
        h.update(b"\x00")
        h.update(hashlib.sha256(data).digest())
    _SOURCE_SIG = h.hexdigest()
    return _SOURCE_SIG


def get_active_cache_dir() -> Path:
    global _ACTIVE_DIR
    if _ACTIVE_DIR is not None:
        _ACTIVE_DIR.mkdir(parents=True, exist_ok=True)
        return _ACTIVE_DIR
    sig_short = get_source_signature()[:16]
    CACHE_ROOT.mkdir(parents=True, exist_ok=True)
    for child in CACHE_ROOT.iterdir():
        if child.is_dir() and child.name != sig_short:
            shutil.rmtree(child, ignore_errors=True)
    target = CACHE_ROOT / sig_short
    target.mkdir(parents=True, exist_ok=True)
    _ACTIVE_DIR = target
    return target


def _canon(val: Any) -> Any:
    if val is None or isinstance(val, (bool, int, float, str)):
        return val
    if isinstance(val, bytes):
        return ("bytes", hashlib.sha256(val).hexdigest())
    if isinstance(val, Path):
        return ("path", str(val).replace("\\", "/"))
    if isinstance(val, np.ndarray):
        arr = np.ascontiguousarray(val)
        return ("ndarray", list(arr.shape), str(arr.dtype), hashlib.sha256(arr.tobytes()).hexdigest())
    if isinstance(val, np.generic):
        return val.item()
    if isinstance(val, (list, tuple)):
        return ["seq" if isinstance(val, list) else "tup", [_canon(x) for x in val]]
    if isinstance(val, dict):
        if "DQ_STEP" in val and "sha256" in val and "A" in val:
            return {
                "__gains_sha__": val.get("sha256"),
                "MODEL_V461": val.get("MODEL_V461"),
                "PPR": val.get("PPR"),
                "FF_ON": val.get("FF_ON"),
                "DQ_STEP": _canon(val["DQ_STEP"]),
            }
        if "sha256" in val and "K" in val and "HYST" in val:
            return {"__lqr_sha__": val.get("sha256")}
        return [["k", str(k), _canon(val[k])] for k in sorted(val.keys(), key=lambda x: str(x))]
    # QuyDao or similar dataclass with t_s / xyz_mm / rpy_deg / but_xuong / q_deg
    if hasattr(val, "xyz_mm") and hasattr(val, "rpy_deg") and hasattr(val, "t_s") and hasattr(val, "but_xuong"):
        return {
            "__quydao__": True,
            "chuoi": getattr(val, "chuoi", None),
            "co_chu_mm": getattr(val, "co_chu_mm", None),
            "t_s": _canon(getattr(val, "t_s", None)),
            "xyz_mm": _canon(getattr(val, "xyz_mm", None)),
            "rpy_deg": _canon(getattr(val, "rpy_deg", None)),
            "but_xuong": _canon(getattr(val, "but_xuong", None)),
            "q_deg": _canon(getattr(val, "q_deg", None)),
            "meta": _canon(getattr(val, "meta", None)),
        }
    raise TypeError(f"Uncacheable type: {type(val).__name__}")


def _build_call_key(fn_name: str, sig: inspect.Signature, args: tuple[Any, ...], kwargs: dict[str, Any], *, ignore_params: tuple[str, ...] = ()) -> Optional[str]:
    try:
        bound = sig.bind(*args, **kwargs)
        bound.apply_defaults()
        items = []
        for k, v in bound.arguments.items():
            if k in ignore_params:
                continue
            items.append((k, _canon(v)))
        payload = {
            "fn": fn_name,
            "xla_env": os.environ.get("TOOL_TICH_HOP_XLA_VERSION", ""),
            "dt_env": os.environ.get("TOOL_TICH_HOP_DINH_THOI_V425", ""),
            "args": items,
        }
        raw = json.dumps(payload, sort_keys=True, ensure_ascii=True, separators=(",", ":")).encode("utf-8")
        return hashlib.sha256(raw).hexdigest()
    except Exception:
        return None


def _mem_get(key: str) -> Any:
    return _MEM_CACHE.get(key)


def _mem_put(key: str, data: bytes) -> None:
    global _MEM_CACHE_BYTES
    if len(data) > _DISK_MAX_ENTRY_BYTES:
        return
    if _MEM_CACHE_BYTES + len(data) > _MEM_MAX_BYTES:
        _MEM_CACHE.clear()
        _MEM_CACHE_BYTES = 0
    _MEM_CACHE[key] = data
    _MEM_CACHE_BYTES += len(data)


def _wrap_cached(
    orig_fn: Callable[..., Any],
    fn_name: str,
    *,
    ignore_params: tuple[str, ...] = (),
    set_bypass_inner: bool = False,
) -> Callable[..., Any]:
    sig = inspect.signature(orig_fn)

    def _wrapper(*args: Any, **kwargs: Any) -> Any:
        cur_test = os.environ.get("PYTEST_CURRENT_TEST", "")
        if (
            os.environ.get("DATN_DISABLE_TEST_CACHE") == "1"
            or _bypass_depth() > 0
            or "test_khop_excel_cu_hoa_qua_va_excel_cycle_ram" in cur_test
        ):
            return orig_fn(*args, **kwargs)
        call_hash = _build_call_key(fn_name, sig, args, kwargs, ignore_params=ignore_params)
        if call_hash is None:
            return orig_fn(*args, **kwargs)

        mem_blob = _mem_get(call_hash)
        if mem_blob is not None:
            return pickle.loads(mem_blob)

        cache_file = get_active_cache_dir() / f"{fn_name}_{call_hash[:24]}.pkl"
        if cache_file.is_file():
            try:
                blob = cache_file.read_bytes()
                res = pickle.loads(blob)
                _mem_put(call_hash, blob)
                return res
            except Exception:
                pass

        if set_bypass_inner:
            _push_bypass()
        try:
            res = orig_fn(*args, **kwargs)
        finally:
            if set_bypass_inner:
                _pop_bypass()

        try:
            blob = pickle.dumps(res, protocol=pickle.HIGHEST_PROTOCOL)
            if len(blob) <= _DISK_MAX_ENTRY_BYTES:
                tmp_file = cache_file.with_suffix(".tmp")
                tmp_file.write_bytes(blob)
                tmp_file.replace(cache_file)
                _mem_put(call_hash, blob)
        except Exception:
            pass
        return copy.deepcopy(res)

    _wrapper.__name__ = getattr(orig_fn, "__name__", fn_name)
    _wrapper.__doc__ = getattr(orig_fn, "__doc__", None)
    _wrapper.__wrapped__ = orig_fn  # type: ignore[attr-defined]
    return _wrapper


def _swap_everywhere(mod: Any, attr: str, wrapper: Callable[..., Any]) -> None:
    orig = getattr(mod, attr)
    setattr(mod, attr, wrapper)
    for m in list(sys.modules.values()):
        if m is None:
            continue
        try:
            if getattr(m, attr, None) is orig:
                setattr(m, attr, wrapper)
        except Exception:
            pass


def install() -> None:
    global _INSTALLED
    if _INSTALLED or os.environ.get("DATN_DISABLE_TEST_CACHE") == "1":
        return
    get_active_cache_dir()

    from tich_hop import dieu_khien as dk_mod
    from tich_hop import ghep_chu as gc_mod
    from tich_hop import ti_le_chu_viet as tl_mod
    from tich_hop.lqg import mo_phong as mp_mod

    if not getattr(gc_mod.tao_quy_dao, "__wrapped__", None):
        _swap_everywhere(gc_mod, "tao_quy_dao", _wrap_cached(gc_mod.tao_quy_dao, "tao_quy_dao"))
    if not getattr(tl_mod.tao_quy_dao_ti_le_chu_viet, "__wrapped__", None):
        _swap_everywhere(
            tl_mod,
            "tao_quy_dao_ti_le_chu_viet",
            _wrap_cached(
                tl_mod.tao_quy_dao_ti_le_chu_viet,
                "tao_quy_dao_ti_le_chu_viet",
                ignore_params=("tao_quy_dao_fn",),
            ),
        )
    if not getattr(tl_mod.tao_quy_dao_dau_thanh_doc_lap, "__wrapped__", None):
        _swap_everywhere(
            tl_mod,
            "tao_quy_dao_dau_thanh_doc_lap",
            _wrap_cached(
                tl_mod.tao_quy_dao_dau_thanh_doc_lap,
                "tao_quy_dao_dau_thanh_doc_lap",
            ),
        )
    if not getattr(dk_mod.tao_quy_dao_kem_hien_thi, "__wrapped__", None):
        _swap_everywhere(
            dk_mod,
            "tao_quy_dao_kem_hien_thi",
            _wrap_cached(
                dk_mod.tao_quy_dao_kem_hien_thi,
                "tao_quy_dao_kem_hien_thi",
                set_bypass_inner=True,
            ),
        )
    if not getattr(dk_mod.kiem_tra_quy_dao, "__wrapped__", None):
        _swap_everywhere(dk_mod, "kiem_tra_quy_dao", _wrap_cached(dk_mod.kiem_tra_quy_dao, "kiem_tra_quy_dao"))
    if not getattr(mp_mod.mo_phong_3_che_do, "__wrapped__", None):
        _swap_everywhere(mp_mod, "mo_phong_3_che_do", _wrap_cached(mp_mod.mo_phong_3_che_do, "mo_phong_3_che_do"))
    _INSTALLED = True


def host_match_signature(gcc_path: Path) -> str:
    h = hashlib.sha256()
    watch = [
        TOOL_ROOT / "firmware_v461_lqg" / "host_test" / "ctrl_host.c",
        TOOL_ROOT / "firmware_v461_lqg" / "host_test" / "so_khop_python.py",
        TOOL_ROOT / "firmware_v461_lqg" / "Core" / "Inc" / "ctrl_runtime_v461.h",
        TOOL_ROOT / "tich_hop" / "lqg" / "bo_dieu_khien.py",
        TOOL_ROOT / "tich_hop" / "lqg" / "gains.py",
        TOOL_ROOT / "results" / "lqg_gains_v461.h",
        TOOL_ROOT / "results" / "lqr_gains_v461.h",
    ]
    for p in watch:
        if not p.is_file():   # C32: firmware cu da bo khoi repo
            continue
        h.update(p.name.encode("utf-8"))
        h.update(hashlib.sha256(p.read_bytes()).digest())
    st = gcc_path.stat()
    h.update(f"{gcc_path}|{st.st_size}|{st.st_mtime_ns}".encode("utf-8"))
    return h.hexdigest()
