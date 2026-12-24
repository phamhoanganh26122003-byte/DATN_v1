"""Goi TOOL_TICH_HOP.tich_hop."""
from .dung_chung.quy_dao import EXCEL_HEADER, QuyDao
from .a_ghep_chu.ghep_chu import tao_quy_dao

__all__ = ["EXCEL_HEADER", "QuyDao", "tao_quy_dao"]


def _chi_duong_tcl() -> None:
    """Python 3.13.0 trên Windows không tìm thấy init.tcl khi chạy trong .venv (cpython #125235) → chỉ thẳng vào Python gốc."""
    import os
    import sys
    from pathlib import Path

    if sys.platform != "win32" or sys.prefix == sys.base_prefix:
        return
    goc = Path(sys.base_prefix) / "tcl"
    for bien, mau, tep in (("TCL_LIBRARY", "tcl[0-9]*.[0-9]*", "init.tcl"), ("TK_LIBRARY", "tk[0-9]*.[0-9]*", "tk.tcl")):
        if not os.environ.get(bien):
            for d in sorted(goc.glob(mau)):
                if (d / tep).is_file():
                    os.environ[bien] = str(d)
                    break


_chi_duong_tcl()
