"""Cấu hình dùng chung cho pytest: sys.path, MPLBACKEND=Agg và 1 root Tk duy nhất trên Windows."""
from __future__ import annotations

import gc
import os
from pathlib import Path
import sys
import tkinter as tk

os.environ.setdefault("MPLBACKEND", "Agg")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("PYTHONDONTWRITEBYTECODE", "1")
sys.dont_write_bytecode = True

TOOL_ROOT = Path(__file__).resolve().parents[1]
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

import pytest  # noqa: E402


def pytest_configure(config) -> None:  # noqa: ARG001
    """Kích hoạt cache kiểm thử (.cache_test/) tự vô hiệu theo SHA-256 trước khi import các test."""
    from tests._test_cache import install as _install_test_cache

    _install_test_cache()


@pytest.fixture(scope="session", autouse=True)
def _shared_tk_root():
    """Giữ duy nhất 1 Tcl/Tk interpreter trong suốt phiên pytest (tránh lỗi multi-Tk trên Python 3.14 Windows)."""
    orig_tk = tk.Tk
    state: dict[str, tk.Tk | None] = {"root": None}

    def _get_or_create_shared_root() -> tk.Tk:
        r = state["root"]
        if r is None:
            r = orig_tk()
            r.withdraw()
            state["root"] = r
        return r

    def _toplevel_as_root(*_args, **_kwargs):
        shared = _get_or_create_shared_root()
        win = tk.Toplevel(shared)
        win.withdraw()
        orig_destroy = win.destroy

        def _safe_destroy() -> None:
            try:
                if win.winfo_exists():
                    orig_destroy()
            except tk.TclError:
                pass
            if "matplotlib.pyplot" in sys.modules:
                try:
                    sys.modules["matplotlib.pyplot"].close("all")
                except Exception:
                    pass
            gc.collect()

        win.destroy = _safe_destroy  # type: ignore[method-assign]
        return win

    tk.Tk = _toplevel_as_root  # type: ignore[assignment]
    try:
        yield
    finally:
        tk.Tk = orig_tk  # type: ignore[assignment]
        r = state["root"]
        state["root"] = None
        if r is not None:
            try:
                r.destroy()
            except tk.TclError:
                pass
        gc.collect()
