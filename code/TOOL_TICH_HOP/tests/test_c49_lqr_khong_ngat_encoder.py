"""C49 (23/12, người dùng yêu cầu): LQR không ngắt bù theo encoder; LQG và mọi bảo vệ khác giữ nguyên."""
import re
import shutil
import struct
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tich_hop import stm32_link as L  # noqa: E402

from tich_hop.duong_dan import FIRMWARE as FW  # noqa: E402


def _ham(s, ten):
    i = s.index("static inline", s.rindex("\n", 0, s.index(ten + "(")))
    return s[i:s.index("}\n", i) + 2]


def test_ngat_bu_theo_tung_che_do(tmp_path):
    gcc = shutil.which("gcc")
    if not gcc:
        pytest.skip("không có gcc")
    h = (FW / "Core/Inc/safety_v461.h").read_text("utf-8")
    c = tmp_path / "t.c"
    c.write_text("#include <stdint.h>\n#include <stdio.h>\n" + _ham(h, "ctrl_inj_err_giam_sat") + _ham(h, "ctrl_inj_should_trip") +
                 "int T(int m,int e,int t){return ctrl_inj_should_trip(ctrl_inj_err_giam_sat(m,e),t,941,448);}\n"
                 "int main(void){printf(\"%d%d%d%d%d%d\",T(1,53000,0),T(1,-53000,448),T(1,0,449),T(3,942,0),T(3,941,0),T(3,0,-449));return 0;}\n")
    subprocess.run([gcc, "-Wall", "-Werror", str(c), "-o", str(tmp_path / "t")], check=True)
    assert subprocess.run([str(tmp_path / "t")], capture_output=True, text=True).stdout == "001101"


def test_main_dung_dung_ham_va_giu_bao_ve_khac():
    m = (FW / "Core/Src/main.c").read_text("utf-8")
    assert len(re.findall(r"ctrl_inj_should_trip\(ctrl_inj_err_giam_sat\(ctrl_v461_mode, e_int\[i\]\), ctrl_inj_req_total\[i\]", m)) == 1
    assert "{325, 941, 1323, 554, 371, 65}" in m and "if(xh_hong)" in m


def test_tool_doc_duoc_co_firmware_moi():
    than = bytes([1, 1]) + struct.pack("<II6f6h6f", 1, 1, *[0.0] * 6, *[0] * 6, *[0.0] * 6)
    for cuoi, kq in ((1, True), (0, False)):
        d = L.decode_ctrl_status_v461(than + struct.pack("<BB6hBB", 0, 0x10, *[0] * 6, 0, cuoi))
        assert d["lqr_bo_qua_encoder"] is kq and d["image_b"]
    assert L.decode_ctrl_status_v461(than)["lqr_bo_qua_encoder"] is False
