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


# Ca kiểm gắn với phần đã bỏ khỏi dự án (C32–C35): bỏ qua kèm lý do để lỗi thật không bị lẫn. Muốn chạy lại: đặt CHAY_TEST_CU=1.
_V424 = "C33: bộ xử lý ảnh V42.4 đã bỏ, chỉ còn V42.5"
_DATN_V1 = "C33: nguồn động học datn_v1 (giao diện v460) đã bỏ, chỉ còn v461"
_TEST_CU = {
    "test_a1_quy_dao_ghep_chu.py": {"test_khop_excel_cu_hoa_qua_va_excel_cycle_ram": _V424},
    "test_ti_le_chu_dong_dang.py": {"test_vuot_tam_voi_khong_tu_thu_nho_va_tuong_thich_hybrid300_topp": _DATN_V1},
}


# Bản tải từ GitHub không kèm nguon_v461, firmware đầy đủ và giao diện điều khiển (mã của tác giả khác): bỏ qua ca kiểm cần các phần đó.
_CAN_NGUON = {
    "test_c20_chuan_he_truc.py": {"test_hang_so_chuan_trung_v461_va_he_truc", "test_fk_v461_va_quy_uoc_rpy"},
    "test_c21_gop_giao_dien.py": {"test_repo_la_v460_cu_khoa_com", "test_mo_bang_dua_quy_dao_mot_chu_com"},
    "test_c29_du_lieu_robot.py": {"test_crc_va_khung_trung_protocol_v461", "test_bo_cham_giu_khung_tool_va_chuyen_nguyen_ven_khung_khac",
                                  "test_lop_bo_giai_ma_co_cham_thay_streamunpacker"},
    "test_c48_code_ko_encoder.py": {"test_chi_thay_dung_ban_do_thi_cu"},
    "test_c51_giao_dien_gon.py": {"test_tu_dung_giao_dien_datn_code_goc"},
    "test_ti_le_chu_dong_dang.py": {"test_gui_mac_dinh_hoa_40_he_so_rong_va_topp"},
}
_CAN_FIRMWARE = {
    "test_c29_du_lieu_robot.py": {"test_ma_thiet_ke_header_firmware_khop"},
    "test_c37_net_tay_va_nap_firmware.py": {"test_nut_nap_trong_tool", "test_firmware_ngat_bu_khi_nan"},
    "test_c40_tre_driver.py": {"test_header_firmware_dung_tre_trong_tool"},
    "test_c49_lqr_khong_ngat_encoder.py": {"test_ngat_bu_theo_tung_che_do", "test_main_dung_dung_ham_va_giu_bao_ve_khac"},
}


def pytest_collection_modifyitems(config, items) -> None:  # noqa: ARG001
    from tich_hop.duong_dan import FIRMWARE
    thieu = [(_CAN_NGUON, "bản tải về không kèm nguon_v461")] if not (TOOL_ROOT / "nguon_v461").is_dir() else []
    thieu += [(_CAN_FIRMWARE, "bản tải về không kèm firmware đầy đủ")] if not (FIRMWARE / "Core" / "Src" / "main.c").is_file() else []
    for it in items:
        ten = getattr(it, "originalname", None) or it.name
        for bang, ly in thieu:
            if ten in bang.get(it.path.name, ()):
                it.add_marker(pytest.mark.skip(reason=ly))
    if os.environ.get("CHAY_TEST_CU") == "1":
        return
    for it in items:
        ly_do = _TEST_CU.get(it.path.name, {}).get(getattr(it, "originalname", None) or it.name)
        if ly_do:
            it.add_marker(pytest.mark.skip(reason=ly_do))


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
