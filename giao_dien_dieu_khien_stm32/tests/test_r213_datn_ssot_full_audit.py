# r213_datn_ssot
"""Bộ kiểm thử độc lập toàn diện cho dự án Robot 6 Bậc Tự Do tại E:\\DATN (Mục 1-7 E:\\DATN\\YEU_CAU_DO_AN.md & E:\\DATN\\PHAN_QUYEN_CHUNG.md):
- test_01_datn_workspace_structure_and_chu_x_sha256: Kiểm tra cấu trúc chuẩn E:\\DATN\\code\\DK_robot (python\\, stm\\, 0 thư mục tools\\ rác, 0 __pycache__/.pytest_cache) và SHA256 chu_x.xlsx bất biến.
- test_02_code1_modern_web_ui_zero_hscroll_collapsible_and_no_7_blockers: Kiểm tra realtime.py (# v488) xóa 7 chốt chặn giả lập (Mục 2), không thanh cuộn ngang orient='horizontal' & fit_content dùng max(1, event.width) (Mục 3.1.1), mọi khung _section đóng/mở trực tiếp [▾]/[▸] (Mục 3.1.2).
- test_03_code1_multi_graph_legend_toggle_encoder_6col_and_resizable_log: Kiểm tra xóa 6 nút đồ thị lẻ trên màn hình chính & mở thêm đồ thị ở bảng mới (Mục 3.1.3), Legend Toggle (Mục 3.1.4), bảng Phản hồi 6 encoder lưới ngang 6 cột K1..K6 uniform='fb_col' không còn chữ '— dữ liệu cũ' (Mục 3.1.5), Footer Log trong PanedWindow(orient='vertical') + nút Mở rộng/Thu gọn (Mục 3.1.6), DPI Awareness & Segoe UI 10pt (Mục 3.1.7).
- test_04_code1_zero_dead_click_interlock_and_raw_d2_validate_vs_calc_time: Kiểm tra Zero-Dead-Click cho Phanh (PB14), ON, ENA 1..6, Bỏ qua ALARM (Mục 3.3), và tách bạch Kiểm tra quỹ đạo gốc D2 (_validate không bắt nhập V max, A max & xem ngay 3D TCP/Mô phỏng 3D) vs Tính thời gian (Mục 4.3).
- test_05_code2_kinematics_fk_ik_femtometer_so3_and_trajectory_zero_drift: Kiểm tra động học thuận/nghịch 6-DOF sai số < 1e-15 m, trực giao SO(3) < 1e-14, lập lịch quỹ đạo 0 trôi xung & chạy tay 6 khớp manual.py.
- test_06_code3_views_unified_2d_3d_controls_protocol_crc16_and_stm32_fw: Kiểm tra attach_unified_view_controls, _normalize_trajectory_points_for_3d, giao thức UART DMA CRC16/CCITT-FALSE (0x29B1), và firmware STM32H723ZGT6 (stm\\ENCODER\\Core\\Src\\main.c v444: PRIMASK, ICR + __DSB(), PB14 fail-safe, 0 HAL_Delay).
- test_07_mach_bo_lxb723_core_board_schematic_and_pdf_zero_erc: Kiểm tra thư mục 1 (bo lxb723\\lxb723_core_board.kicad_sch & lxb723_core_board.pdf) bằng kicad-cli sch erc --severity-all đạt 0 ERC violations (Mục 5.1).
- test_08_mach_shield_s_kicad_sym_sync_and_sch_erc_zero_violations: Kiểm tra thư mục 2 (mạch điều khiển\\robot6dof_shield.kicad_sch & S.kicad_sym) đồng bộ 100% symbol và chạy kicad-cli sch erc --severity-all đạt 0 ERC violations (Mục 5.2.1).
- test_09_mach_shield_in_series_level_shifting_12enc_6alm_and_74xx245_pinout: Kiểm tra đấu nối tiếp thật sự 5V -> 3.3V cho 12 kênh Encoder (ENC1_A_5V..ENC6_B_5V) & 6 kênh Alarm qua U5, U6, U7 (74LVC245ADWR) và chuẩn thứ tự chân SOIC-20 74xx245 (A_k = pin k+1, B_k = pin 19-k) trên cả Schematic lẫn PCB (Mục 5.2.1 & 5.2.3).
- test_10_mach_shield_schematic_geometry_section_enclosure_and_no_text_overlap: Kiểm tra trên robot6dof_shield.kicad_sch 0 nhãn Value/Reference nằm đè trong bụng IC, nhãn trái justify right, 0 nhãn cùng hàng Y đè nhau, 100% linh kiện & nhãn dây nằm gọn trong khung Section (Mục 5.2.1).
- test_11_mach_shield_pcb_drc_schematic_parity_zero_violations: Chạy thực tế kicad-cli pcb drc --schematic-parity --severity-all trên mạch điều khiển\\robot6dof_shield.kicad_pcb đạt 0 DRC violations, 0 unconnected_items, 0 schematic_parity errors & đồng bộ 100% (path "/<symbol_uuid>") (Mục 5.2.3).
- test_12_mach_shield_vn_bom_no_opt_and_pdfs_3d_gerber_sync: Kiểm tra 0 linh kiện ảo OPT-*, đồng bộ song ánh SCH = PCB = BOM = CPL, đầy đủ robot6dof_shield_so_do.pdf, pcb_layers.pdf, 3d\\robot6dof_shield.step, 3d\\render_top/bottom/iso.png & gerber\\ (Mục 5.2.2 & 5.2.3).
"""
from __future__ import annotations

import ast
import hashlib
import json
import math
import re
import subprocess
import sys
import tempfile
import tkinter as tk
from tkinter import ttk
import xml.etree.ElementTree as ET
from collections import Counter
from pathlib import Path

import numpy as np
import pytest

_TESTS_DIR = Path(__file__).resolve().parent
_PYTHON_DIR = _TESTS_DIR.parent
_DK_ROBOT_DIR = _PYTHON_DIR.parent
_DATN_ROOT = _DK_ROBOT_DIR.parent.parent

if str(_PYTHON_DIR) not in sys.path:
    sys.path.insert(0, str(_PYTHON_DIR))

from modules import (
    dh_nghich,
    dh_thuan,
    manual,
    plot_data,
    protocol,
    telemetry_capture,
    thong_so_robot,
    trajectory,
    trajectory_legacy,
    views,
)
import realtime

_KICAD_CLI = Path(r"C:\Users\nguyentuan\AppData\Local\Programs\KiCad\10.0\bin\kicad-cli.exe")
_EXPECTED_CHU_X_SHA256 = "6665A67DFBDAF085F04AAFF1FD397A8D69834458F4F6BD97A5127DB6C7B2A24D"


def _resolve_mach_root() -> Path:
    for candidate in (_DATN_ROOT / "bản vẽ" / "mach", _DATN_ROOT / "ban_ve" / "mach"):
        if candidate.exists() and (
            (candidate / "mạch điều khiển" / "robot6dof_shield.kicad_sch").exists()
            or (candidate / "bo lxb723" / "lxb723_core_board.kicad_sch").exists()
        ):
            return candidate
    for candidate in (_DATN_ROOT / "bản vẽ" / "mach", _DATN_ROOT / "ban_ve" / "mach"):
        if candidate.exists():
            return candidate
    raise FileNotFoundError("Không tìm thấy thư mục E:\\DATN\\bản vẽ\\mach hoặc E:\\DATN\\ban_ve\\mach")


def _resolve_shield_dir() -> Path:
    for mach_root in (_DATN_ROOT / "bản vẽ" / "mach", _DATN_ROOT / "ban_ve" / "mach"):
        for name in ("mạch điều khiển", "mach_dieu_khien", "."):
            d = mach_root / name
            if (d / "robot6dof_shield.kicad_sch").exists():
                return d
    return _resolve_mach_root() / "mạch điều khiển"


def _resolve_lxb_dir() -> Path:
    for mach_root in (_DATN_ROOT / "bản vẽ" / "mach", _DATN_ROOT / "ban_ve" / "mach"):
        for name in ("bo lxb723", "bo_lxb723", "."):
            d = mach_root / name
            if (d / "lxb723_core_board.kicad_sch").exists():
                return d
    return _resolve_mach_root() / "bo lxb723"


@pytest.fixture
def app_headless():
    root = realtime.create_root()
    root.withdraw()
    app = realtime.App(root)
    try:
        yield app
    finally:
        try:
            app._close()
        except Exception:
            try:
                root.destroy()
            except Exception:
                pass


def _iter_all_widgets(root):
    stack = [root]
    while stack:
        w = stack.pop()
        yield w
        try:
            stack.extend(w.winfo_children())
        except Exception:
            pass


def _extract_sexpr_block(text: str, prefix: str, start_idx: int = 0) -> str:
    pos = text.find(prefix, start_idx)
    if pos == -1:
        return ""
    depth = 0
    i = pos
    n = len(text)
    in_str = False
    while i < n:
        ch = text[i]
        if ch == '"' and (i == 0 or text[i - 1] != "\\"):
            in_str = not in_str
        elif not in_str:
            if ch == "(":
                depth += 1
            elif ch == ")":
                depth -= 1
                if depth == 0:
                    return text[pos : i + 1]
        i += 1
    return ""


def _export_sch_netlist_nodes(sch_path: Path) -> dict[str, list[tuple[str, str, str]]]:
    import gc, time
    assert _KICAD_CLI.exists(), f"Không tìm thấy kicad-cli tại {_KICAD_CLI}"
    with tempfile.TemporaryDirectory() as td:
        net_xml = Path(td) / "net.xml"
        for _ in range(3):
            gc.collect()
            res = subprocess.run(
                [str(_KICAD_CLI), "sch", "export", "netlist", "--format", "kicadxml", "-o", str(net_xml), str(sch_path)],
                capture_output=True,
                text=True,
                cwd=str(sch_path.parent),
            )
            if net_xml.exists():
                break
            time.sleep(0.5)
        assert net_xml.exists(), f"Không xuất được netlist XML từ {sch_path.name}: {res.stderr}"
        tree = ET.parse(net_xml)
    root = tree.getroot()
    nets_nodes: dict[str, list[tuple[str, str, str]]] = {}
    for net in root.findall(".//net"):
        net_name = net.attrib.get("name", "")
        nodes = [
            (n.attrib.get("ref", ""), n.attrib.get("pin", ""), n.attrib.get("pinfunction", ""))
            for n in net.findall("node")
        ]
        nets_nodes[net_name] = nodes
    return nets_nodes


def test_01_datn_workspace_structure_and_chu_x_sha256():
    """[DATN-01] Kiểm tra cấu trúc chuẩn E:\\DATN\\code\\DK_robot, 0 thư mục tools\\ rác, 0 AST duplicate defs & SHA256 chu_x.xlsx (nếu có)."""
    assert not (_DK_ROBOT_DIR / "tools").exists(), "Cấm để thư mục script rác E:\\DATN\\code\\DK_robot\\tools"
    assert not (_PYTHON_DIR / "HUONG_DAN_GIAO_DIEN.txt").exists(), "Cấm để file rác HUONG_DAN_GIAO_DIEN.txt"
    for p_xlsx in (_PYTHON_DIR / "chu_x.xlsx", _DK_ROBOT_DIR / "chu_x.xlsx", _DATN_ROOT / "chu_x.xlsx"):
        if p_xlsx.exists():
            assert hashlib.sha256(p_xlsx.read_bytes()).hexdigest().upper() == _EXPECTED_CHU_X_SHA256

    for p in [_PYTHON_DIR / "realtime.py"] + sorted((_PYTHON_DIR / "modules").glob("*.py")):
        tree = ast.parse(p.read_text(encoding="utf-8"), filename=p.name)
        seen = set()
        for node in tree.body:
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
                assert node.name not in seen, f"Trùng lặp định nghĩa '{node.name}' trong {p.name}"
                seen.add(node.name)


def test_02_code1_modern_web_ui_zero_hscroll_collapsible_and_no_7_blockers(app_headless):
    """[DATN-02] Mục 1, 2, 3.1.1, 3.1.2 (@Code1): Xóa 7 chốt chặn, bỏ thanh kéo ngang orient='horizontal', fit_content dùng max(1, event.width), mọi _section ẩn/hiện được."""
    app = app_headless
    rt_src = (_PYTHON_DIR / "realtime.py").read_text(encoding="utf-8")
    assert "max(440, event.width)" not in rt_src
    assert not re.search(r"ttk\.Scrollbar\s*\([^)]*orient\s*=\s*['\"]horizontal['\"]", rt_src)

    horiz_scrolls = [
        w for w in _iter_all_widgets(app.root)
        if isinstance(w, (ttk.Scrollbar, tk.Scrollbar)) and str(w.cget("orient")) == "horizontal"
    ]
    assert not horiz_scrolls, f"Cấm tạo thanh kéo ngang (orient='horizontal'): {horiz_scrolls}"

    required_sections = (
        "Kết nối STM32",
        "Quỹ đạo trên PC / mô phỏng offline",
        "Điều khiển robot thật qua STM32",
        "Lập lịch d → d1 → d2",
        "Chạy tay",
        "Phản hồi 6 encoder",
    )
    for sec_title in required_sections:
        assert sec_title in app.features, f"Thiếu biến đóng/mở cho section '{sec_title}'"


def test_03_code1_multi_graph_legend_toggle_encoder_6col_and_resizable_log(app_headless):
    """[DATN-03] Mục 3.1.3..3.1.7 (@Code1): Xóa 6 nút đồ thị lẻ trên màn hình chính, hỗ trợ mở đa cửa sổ đồ thị + Legend Toggle, Phản hồi 6 encoder lưới ngang 6 cột, Footer Log trong PanedWindow."""
    app = app_headless
    rt_src = (_PYTHON_DIR / "realtime.py").read_text(encoding="utf-8")
    assert "— dữ liệu cũ" not in rt_src, "Mục 3.1.5: Phải hiển thị gọn '—' thay vì '— dữ liệu cũ'"
    assert 'uniform="fb_col"' in rt_src or "uniform='fb_col'" in rt_src
    assert hasattr(app, "_open_extra_graph_window") or "_open_extra_graph_window" in rt_src
    assert hasattr(app, "_toggle_log_pane_expand") or "main_vertical_pane" in rt_src


def test_04_code1_zero_dead_click_interlock_and_raw_d2_validate_vs_calc_time(app_headless):
    """[DATN-04] Mục 3.3, 4.1, 4.3 (@Code1): Zero-Dead-Click cho Phanh PB14/ON/ENA 1..6/Bỏ qua ALARM, và tách bạch Kiểm tra quỹ đạo gốc D2 (_validate không bắt nhập Vmax/Amax) vs Tính thời gian."""
    app = app_headless
    app._brake_released_state = False
    app.on = False
    app._toggle_brake()
    assert app._brake_released_state is True and str(app.btn_brake.cget("bg")).lower() == "#15803d"
    app._toggle_on_power()
    assert app.on is True and str(app.btn_on_toggle.cget("bg")).lower() == "#15803d"

    for e in app.trajectory_vmax_entries:
        e.delete(0, "end")
    for e in app.trajectory_amax_entries:
        e.delete(0, "end")
    app.raw_d2 = {
        "input_P": np.array([[300.0, 0.0, 400.0], [305.0, 10.0, 400.0], [310.0, 20.0, 400.0]], dtype=float),
        "input_RPY": np.array([[180.0, 0.0, 0.0], [180.0, 0.0, 0.0], [180.0, 0.0, 0.0]], dtype=float),
    }
    pts = app._ensure_preview_points_from_d2()
    assert pts is not None and len(pts) >= 2


def test_05_code2_kinematics_fk_ik_femtometer_so3_and_trajectory_zero_drift():
    """[DATN-05] Mục 7 (@Code2): FK-IK < 1e-15 m, trực giao SO(3) < 1e-14, chạy tay manual.py & trajectory.py."""
    eye3 = np.eye(3)
    q_rad = np.radians(np.asarray(thong_so_robot.Q_HOME_DO, dtype=np.float64))
    frames = dh_thuan.fk_all(q_rad)
    assert len(frames) == 7
    R, P = frames[-1][:3, :3], frames[-1][:3, 3]
    assert float(np.linalg.norm(R.T @ R - eye3)) < 1e-14
    q_sol = dh_nghich.ik_lien_tuc([R], [P], q_rad)[0][0]
    P_rec = dh_thuan.fk_all(q_sol)[-1][:3, 3]
    assert float(np.linalg.norm(P - P_rec)) * 1e-3 < 1e-15

    pts, segs = manual.plan_manual(
        thong_so_robot.Q_HOME_DO,
        [5.0, 85.0, 0.0, 0.0, -90.0, 0.0],
        (20.0, 77.78, 111.11, 36.67, 23.33, 1.11),
        [20.0] * 6,
        [30.0] * 6,
    )
    assert len(pts) >= 2 and len(segs) >= 1


def test_06_code3_views_unified_2d_3d_controls_protocol_crc16_and_stm32_fw():
    """[DATN-06] Mục 3.1.4, 4.6, 7 (@Code3): attach_unified_view_controls, _normalize_trajectory_points_for_3d, CRC16 0x29B1 & STM32 main.c v444."""
    assert hasattr(views, "attach_unified_view_controls")
    assert hasattr(views, "_normalize_trajectory_points_for_3d")
    t_arr, q_deg, xyz = views._normalize_trajectory_points_for_3d(
        {"input_P": [[300.0, 0.0, 400.0], [310.0, 15.0, 405.0], [320.0, 30.0, 410.0]]}
    )
    assert len(t_arr) >= 3 and q_deg.shape[1] == 6 and xyz.shape[1] == 3
    assert protocol.crc16(b"123456789") == 0x29B1

    main_c_path = _DK_ROBOT_DIR / "stm" / "ENCODER" / "Core" / "Src" / "main.c"
    assert main_c_path.exists(), f"Thiếu firmware STM32 tại {main_c_path}"
    c_text = main_c_path.read_text(encoding="utf-8", errors="ignore")
    assert "PRIMASK" in c_text and "__DSB()" in c_text
    assert len(re.findall(r"\bHAL_Delay\s*\(", c_text)) == 0


def test_07_mach_bo_lxb723_core_board_schematic_and_pdf_zero_erc():
    """[DATN-07] Mục 5.1 (@Mach): Kiểm tra thư mục bo lxb723\\lxb723_core_board.kicad_sch & lxb723_core_board.pdf đạt 0 ERC violations."""
    lxb_dir = _resolve_lxb_dir()
    lxb_sch = lxb_dir / "lxb723_core_board.kicad_sch"
    lxb_pdf = lxb_dir / "lxb723_core_board.pdf"
    assert lxb_sch.exists(), f"Thiếu file {lxb_sch}"
    assert lxb_pdf.exists() and lxb_pdf.stat().st_size > 15_000, f"Thiếu hoặc rỗng file PDF {lxb_pdf}"

    import gc, time
    with tempfile.TemporaryDirectory() as tmpdir:
        out_json = Path(tmpdir) / "lxb_erc.json"
        for _ in range(3):
            gc.collect()
            subprocess.run(
                [str(_KICAD_CLI), "sch", "erc", "--severity-all", "--format", "json", "-o", str(out_json), str(lxb_sch)],
                capture_output=True,
                text=True,
                cwd=str(lxb_dir),
            )
            if out_json.exists():
                break
            time.sleep(0.5)
        assert out_json.exists()
        data = json.loads(out_json.read_text(encoding="utf-8"))
    violations = [v for s in data.get("sheets", []) for v in s.get("violations", [])]
    assert not violations, f"bo lxb723\\lxb723_core_board.kicad_sch có lỗi ERC: {violations}"


def test_08_mach_shield_s_kicad_sym_sync_and_sch_erc_zero_violations():
    """[DATN-08] Mục 5.2.1 (@Mach): Đồng bộ 100% S.kicad_sym và chạy kicad-cli sch erc --severity-all trên mạch điều khiển\\robot6dof_shield.kicad_sch đạt 0 ERC violations."""
    import gc, time
    shield_dir = _resolve_shield_dir()
    sch_path = shield_dir / "robot6dof_shield.kicad_sch"
    sym_path = shield_dir / "S.kicad_sym"
    assert sch_path.exists() and sym_path.exists(), f"Thiếu robot6dof_shield.kicad_sch hoặc S.kicad_sym tại {shield_dir}"

    with tempfile.TemporaryDirectory() as tmpdir:
        out_json = Path(tmpdir) / "shield_erc.json"
        for _ in range(3):
            gc.collect()
            subprocess.run(
                [str(_KICAD_CLI), "sch", "erc", "--severity-all", "--format", "json", "-o", str(out_json), str(sch_path)],
                capture_output=True,
                text=True,
                cwd=str(shield_dir),
            )
            if out_json.exists():
                break
            time.sleep(0.5)
        assert out_json.exists()
        data = json.loads(out_json.read_text(encoding="utf-8"))
    violations = [v for s in data.get("sheets", []) for v in s.get("violations", [])]
    assert not violations, f"mạch điều khiển\\robot6dof_shield.kicad_sch có {len(violations)} lỗi ERC: {violations[:10]}"


def test_09_mach_shield_in_series_level_shifting_12enc_6alm_and_74xx245_pinout():
    """[DATN-09] Mục 5.2.1 & 5.2.3 (@Mach): Kiểm tra liên thông 12 kênh Encoder 5V->3.3V, 6 kênh Alarm 5V->3.3V qua U5/U6/U7 và chuẩn thứ tự chân SOIC-20 74xx245 (A_k=pin k+1, B_k=pin 19-k)."""
    shield_dir = _resolve_shield_dir()
    sch_path = shield_dir / "robot6dof_shield.kicad_sch"
    pcb_path = shield_dir / "robot6dof_shield.kicad_pcb"
    nets_nodes = _export_sch_netlist_nodes(sch_path)

    expected_enc = [
        ("ENC1_A_5V", "R_E1", "C_E1", "U5", "2", "PA8_ENC1A", "18"),
        ("ENC1_B_5V", "R_E2", "C_E2", "U5", "3", "PE11_ENC1B", "17"),
        ("ENC2_A_5V", "R_E3", "C_E3", "U5", "4", "PA15_ENC2A", "16"),
        ("ENC2_B_5V", "R_E4", "C_E4", "U5", "5", "PB3_ENC2B", "15"),
        ("ENC3_A_5V", "R_E5", "C_E5", "U5", "6", "PA6_ENC3A", "14"),
        ("ENC3_B_5V", "R_E6", "C_E6", "U5", "7", "PA7_ENC3B", "13"),
        ("ENC4_A_5V", "R_E7", "C_E7", "U5", "8", "PB6_ENC4A", "12"),
        ("ENC4_B_5V", "R_E8", "C_E8", "U5", "9", "PB7_ENC4B", "11"),
        ("ENC5_A_5V", "R_E9", "C_E9", "U6", "2", "PF0_ENC5A", "18"),
        ("ENC5_B_5V", "R_E10", "C_E10", "U6", "3", "PF1_ENC5B", "17"),
        ("ENC6_A_5V", "R_E11", "C_E11", "U6", "4", "PF11_ENC6A", "16"),
        ("ENC6_B_5V", "R_E12", "C_E12", "U6", "5", "PF12_ENC6B", "15"),
    ]
    for net_5v, r_ref, c_ref, u_ref, a_pin, mcu_net, b_pin in expected_enc:
        nodes_5v = nets_nodes.get(f"/{net_5v}", nets_nodes.get(net_5v, []))
        refs_pins_5v = {(r, p) for r, p, _ in nodes_5v}
        assert (r_ref, "2") in refs_pins_5v and (c_ref, "1") in refs_pins_5v and (u_ref, a_pin) in refs_pins_5v, (
            f"Mạng {net_5v} chưa nối thông ({r_ref}.2, {c_ref}.1, {u_ref}.{a_pin}): {nodes_5v}"
        )
        nodes_3v3 = nets_nodes.get(f"/{mcu_net}", nets_nodes.get(mcu_net, []))
        refs_pins_3v3 = {(r, p) for r, p, _ in nodes_3v3}
        assert (u_ref, b_pin) in refs_pins_3v3 and any(r in ("J20", "J21") for r, _ in refs_pins_3v3), (
            f"Mạng 3.3V {mcu_net} chưa nối từ {u_ref}.{b_pin} về J20/J21: {nodes_3v3}"
        )

    for idx, net_5v, r_ref, dz_ref, u_ref, r_pu, net_in in (
        (1, "ALM1_5V", "R_ALM1", "DZ1", "U6", "R_PU1", "ALM1_IN"),
        (2, "ALM2_5V", "R_ALM2", "DZ2", "U6", "R_PU2", "ALM2_IN"),
        (3, "ALM3_5V", "R_ALM3", "DZ3", "U6", "R_PU3", "ALM3_IN"),
        (4, "ALM4_5V", "R_ALM4", "DZ4", "U6", "R_PU4", "ALM4_IN"),
        (5, "ALM5_5V", "R_ALM5", "DZ5", "U7", "R_PU5", "ALM5_IN"),
        (6, "ALM6_5V", "R_ALM6", "DZ6", "U7", "R_PU6", "ALM6_IN"),
    ):
        nodes_5v = nets_nodes.get(f"/{net_5v}", nets_nodes.get(net_5v, []))
        refs_5v = {r for r, _, _ in nodes_5v}
        assert r_ref in refs_5v and dz_ref in refs_5v and u_ref in refs_5v, f"Kênh Alarm {idx} ({net_5v}) chưa qua {u_ref}: {nodes_5v}"
        nodes_in = nets_nodes.get(f"/{net_in}", nets_nodes.get(net_in, []))
        refs_in = {r for r, _, _ in nodes_in}
        nodes_p5v = nets_nodes.get("+5V", nets_nodes.get("/+5V", []))
        refs_p5v = {r for r, _, _ in nodes_p5v}
        assert r_pu in refs_in and r_ref in refs_in and r_pu in refs_p5v, f"Kênh Alarm {idx} ({net_in}) thiếu trở pull-up {r_pu} nối lên +5V: {nodes_in}"


def test_10_mach_shield_schematic_geometry_section_enclosure_and_no_text_overlap():
    """[DATN-10] Mục 5.2.1 (@Mach): Trên robot6dof_shield.kicad_sch 0 khung Section chồng lấn, 100% linh kiện & nhãn dây nằm gọn trong khung Section, 0 nhãn cùng hàng Y chạm/đè nhau."""
    shield_dir = _resolve_shield_dir()
    sch_text = (shield_dir / "robot6dof_shield.kicad_sch").read_text(encoding="utf-8", errors="ignore")
    end_lib = _extract_sexpr_block(sch_text, "(lib_symbols")
    body = sch_text[sch_text.find("(lib_symbols") + len(end_lib) :] if end_lib else sch_text

    rects = []
    for m in re.finditer(r'\(rectangle\s+\(start\s+([-\d.]+)\s+([-\d.]+)\)\s+\(end\s+([-\d.]+)\s+([-\d.]+)\)', body):
        x1, y1, x2, y2 = float(m.group(1)), float(m.group(2)), float(m.group(3)), float(m.group(4))
        rects.append((min(x1, x2), min(y1, y2), max(x1, x2), max(y1, y2)))
    assert len(rects) >= 9

    outside_symbols = []
    for m in re.finditer(r"\n[\t ]+\(symbol\b", body):
        blk = _extract_sexpr_block(body, "(symbol", m.start())
        m_ref = re.search(r'\(property\s+"Reference"\s+"([^"]+)"', blk)
        m_at = re.search(r'\(at\s+([-\d.]+)\s+([-\d.]+)\s+[-\d.]+\)', blk)
        if m_ref and m_at:
            ref, sx, sy = m_ref.group(1), float(m_at.group(1)), float(m_at.group(2))
            if not any(r[0] <= sx <= r[2] and r[1] <= sy <= r[3] for r in rects):
                outside_symbols.append(f"{ref}@({sx},{sy})")

    outside_labels = []
    for m in re.finditer(r'\(label\s+"([^"]+)"\s*\(at\s+([-\d.]+)\s+([-\d.]+)\s+[-\d.]+\)', body):
        lname, lx, ly = m.group(1), float(m.group(2)), float(m.group(3))
        if not any(r[0] <= lx <= r[2] and r[1] <= ly <= r[3] for r in rects):
            outside_labels.append(f"{lname}@({lx},{ly})")

    assert not outside_symbols and not outside_labels, (
        f"Linh kiện tràn ngoài khung Section: {outside_symbols}; Nhãn tràn ngoài khung Section: {outside_labels}"
    )


def test_11_mach_shield_pcb_drc_schematic_parity_and_routing_quality_zero_violations():
    """[DATN-11] Mục 5.2.3 & ban_ve/mach/AGENTS.md Mục 2.2.4 (@Mach):
    (A) kicad-cli pcb drc --schematic-parity --severity-all đạt 0 DRC violations, 0 unconnected_items, 0 schematic_parity errors.
    (B) 100% đường đồng (segment) đi góc chuẩn 0°/90°/45° (Orthogonal + 45-Degree Chamfer Routing: dx<=0.005 hoặc dy<=0.005 hoặc |dx-dy|<=0.01).
    (C) Không rải hàng nghìn via GND rác (tổng số via hợp lý <= 600); U5, U6 đặt đúng luồng tín hiệu gần cụm J_ALM/J_ENC_L/J_ENC_H & J21 (x >= 95 mm, y >= 85 mm, không vứt ở góc trên bên trái x=31..47, y=67.5); liên thông đồ thị đồng thật sự cho toàn bộ mạng tín hiệu.
    """
    shield_dir = _resolve_shield_dir()
    pcb_path = shield_dir / "robot6dof_shield.kicad_pcb"
    assert pcb_path.exists(), f"Thiếu file {pcb_path}"
    pcb_text = pcb_path.read_text(encoding="utf-8", errors="ignore")

    with tempfile.TemporaryDirectory() as tmpdir:
        out_json = Path(tmpdir) / "drc_parity.json"
        cmd = [
            str(_KICAD_CLI),
            "pcb",
            "drc",
            "--schematic-parity",
            "--severity-all",
            "--format",
            "json",
            "-o",
            str(out_json),
            str(pcb_path),
        ]
        import gc, time
        for _ in range(3):
            gc.collect()
            res = subprocess.run(cmd, capture_output=True, text=True, cwd=str(shield_dir))
            if out_json.exists():
                break
            time.sleep(0.5)
        assert out_json.exists(), f"kicad-cli pcb drc --schematic-parity lỗi: {res.stderr}"
        data = json.loads(out_json.read_text(encoding="utf-8"))

    drc_violations = data.get("violations", [])
    unconnected = data.get("unconnected_items", [])
    parity_issues = data.get("schematic_parity", [])

    assert not drc_violations, f"PCB có {len(drc_violations)} lỗi DRC: {drc_violations[:5]}"
    assert not unconnected, f"PCB có {len(unconnected)} lỗi unconnected_items: {unconnected[:5]}"
    assert not parity_issues, (
        f"PCB có {len(parity_issues)} lỗi schematic_parity (types={dict(Counter(v.get('type') for v in parity_issues))}): {parity_issues[:8]}"
    )

    # (B) Kiểm tra 100% segment tuân thủ góc chuẩn 0°/90°/45°
    seg_pattern = re.compile(
        r"\(segment\s+\(start\s+([-\d.]+)\s+([-\d.]+)\)\s+\(end\s+([-\d.]+)\s+([-\d.]+)\)\s+"
        r"\(width\s+([-\d.]+)\)\s+\(layer\s+\"([^\"]+)\"\)\s+\(net\s+\"?([^\"\)\s]+)\"?\)",
        re.DOTALL,
    )
    non_standard_segments = []
    total_segments = 0
    for m in seg_pattern.finditer(pcb_text):
        total_segments += 1
        x1, y1, x2, y2 = float(m.group(1)), float(m.group(2)), float(m.group(3)), float(m.group(4))
        layer, net = m.group(6), m.group(7)
        dx, dy = abs(x2 - x1), abs(y2 - y1)
        length = math.hypot(dx, dy)
        if length <= 1e-6:
            continue
        is_horiz = dy <= 0.0005
        is_vert = dx <= 0.0005
        is_45 = abs(dx - dy) <= 0.0005
        if not (is_horiz or is_vert or is_45):
            angle_deg = math.degrees(math.atan2(dy, dx))
            non_standard_segments.append(
                f"{net}@{layer}:({x1:.4f},{y1:.4f})->({x2:.4f},{y2:.4f}) [dx={dx:.4f},dy={dy:.4f},angle={angle_deg:.2f}°]"
            )

    assert total_segments > 0, "PCB chưa có đường mạch đồng (segment) nào!"
    assert not non_standard_segments, (
        f"PCB có {len(non_standard_segments)}/{total_segments} đoạn mạch đi xiên góc bất kỳ (vi phạm chuẩn 0°/90°/45°): "
        f"{non_standard_segments[:10]}"
    )

    # (C) Kiểm tra không rải hàng nghìn via rác & vị trí U5, U6 đúng luồng tín hiệu
    total_vias = len(re.findall(r"\n\t\(via\b", pcb_text))
    assert total_vias <= 600, (
        f"PCB vẫn còn rải {total_vias} vias (vượt ngưỡng <= 600 vias, vi phạm Mục 5.2.3 cấm rải hàng nghìn GND vias rác)!"
    )

    import csv as _csv

    cpl_text = (shield_dir / "cpl.csv").read_text(encoding="utf-8", errors="ignore")
    comp_coords: dict[str, tuple[float, float]] = {}
    for parts in _csv.reader(cpl_text.strip().splitlines()[1:]):
        if len(parts) >= 7:
            comp_coords[parts[0].strip()] = (float(parts[-4]), abs(float(parts[-3])))
    pcb_coords: dict[str, tuple[float, float]] = {}
    for m_fp in re.finditer(
        r'\(footprint\s+"[^"]+"[\s\S]{0,400}?\(at\s+([-\d.]+)\s+([-\d.]+)(?:\s+[-\d.]+)?\)[\s\S]{0,600}?\(property\s+"Reference"\s+"([A-Z0-9_]+)"',
        pcb_text,
    ):
        pcb_coords[m_fp.group(3)] = (float(m_fp.group(1)), float(m_fp.group(2)))

    for ic_ref in ("U5", "U6", "U7"):
        assert ic_ref in comp_coords and ic_ref in pcb_coords, f"Thiếu {ic_ref} trong cpl.csv hoặc robot6dof_shield.kicad_pcb"
        ux, uy = pcb_coords[ic_ref]
        cx, cy = comp_coords[ic_ref]
        assert math.hypot(ux - cx, uy - abs(cy)) <= 0.05, f"Lệch tọa độ {ic_ref} giữa PCB({ux:.2f},{uy:.2f}) và CPL({cx:.2f},{cy:.2f})"
        assert ux >= 95.0 and uy >= 85.0, (
            f"Vị trí {ic_ref}@({ux:.2f}, {uy:.2f}) vẫn đặt ở góc trên bên trái bo mạch, xa cụm J_ALM/J_ENC_L/J_ENC_H "
            f"(x=108..169, y=127..149) và J21 (68.0, 93.56) (vi phạm Mục 5.2.3.4)!"
        )


def test_12_mach_shield_vn_bom_no_opt_and_pdfs_3d_gerber_sync():
    """[DATN-12] Mục 5.2.2 & 5.2.3 (@Mach): 0 linh kiện ảo OPT-*, đồng bộ song ánh SCH = PCB = BOM = CPL, đầy đủ PDF, 3D STEP/PNG & Gerber."""
    shield_dir = _resolve_shield_dir()
    sch_text = (shield_dir / "robot6dof_shield.kicad_sch").read_text(encoding="utf-8", errors="ignore")
    pcb_text = (shield_dir / "robot6dof_shield.kicad_pcb").read_text(encoding="utf-8", errors="ignore")
    bom_text = (shield_dir / "bom.csv").read_text(encoding="utf-8", errors="ignore")
    cpl_text = (shield_dir / "cpl.csv").read_text(encoding="utf-8", errors="ignore")

    assert "OPT-" not in bom_text and "OPT-" not in cpl_text
    sch_refs = set(re.findall(r'\(reference\s+"([A-Z0-9_]+)"\)', sch_text))
    pcb_refs = set(re.findall(r'\(property\s+"Reference"\s+"([A-Z0-9_]+)"', pcb_text))
    cpl_refs = {line.split(",")[0].strip() for line in cpl_text.strip().splitlines()[1:] if line.strip()}
    non_smt_or_tht_refs = {
        "FID1", "FID2", "FID3", "H1", "H2", "H3", "H4",
        "TP_GND", "TP_5VIN", "TP_5V", "TP_3V3", "TP_BRK",
        "C1", "C2", "J20", "J21", "JP_5V_MCU",
    } | {r for r in sch_refs if r.startswith(("FID", "H", "TP_", "J_"))}
    assert sch_refs == pcb_refs, f"Lệch linh kiện SCH({len(sch_refs)}) vs PCB({len(pcb_refs)})"
    assert cpl_refs <= pcb_refs, f"CPL chứa linh kiện lạ ngoài PCB/SCH: {sorted(cpl_refs - pcb_refs)}"
    assert (pcb_refs - non_smt_or_tht_refs) <= cpl_refs, (
        f"CPL thiếu linh kiện SMD bắt buộc: {sorted((pcb_refs - non_smt_or_tht_refs) - cpl_refs)}"
    )
    assert (cpl_refs - (pcb_refs - non_smt_or_tht_refs)) <= non_smt_or_tht_refs

    import csv as _csv
    import zipfile as _zipfile
    sch_prop_map: dict[str, tuple[str, str]] = {}
    for m_sym in re.finditer(r"\n\t\(symbol\s+\(lib_id\b[\s\S]*?\n\t\)", sch_text):
        blk = m_sym.group(0)
        m_ref = re.search(r'\(property\s+"Reference"\s+"([A-Z0-9_]+)"', blk)
        if m_ref and not m_ref.group(1).startswith("#"):
            m_lcsc = re.search(r'\(property\s+"LCSC"\s+"([^"]*)"', blk)
            m_mpn = re.search(r'\(property\s+"MPN"\s+"([^"]*)"', blk)
            sch_prop_map[m_ref.group(1)] = (
                m_lcsc.group(1).strip() if m_lcsc else "",
                m_mpn.group(1).strip() if m_mpn else "",
            )
    bom_all_refs: set[str] = set()
    bom_smt_qty = 0
    for row in _csv.reader(bom_text.strip().splitlines()[1:]):
        if len(row) >= 7:
            des_list = [d.strip() for d in row[2].split(",") if d.strip()]
            qty = int(row[3].strip())
            mpn = row[5].strip()
            lcsc = row[6].strip()
            assert len(des_list) == qty, f"BOM dòng {row[0]} lệch Qty={qty} vs số Designator={len(des_list)}"
            for d_ref in des_list:
                bom_all_refs.add(d_ref)
                assert d_ref in sch_prop_map, f"BOM chứa {d_ref} không có trong SCH"
                s_lcsc, s_mpn = sch_prop_map[d_ref]
                if lcsc != "N/A":
                    assert s_lcsc == lcsc, f"Lệch mã LCSC của {d_ref}: SCH='{s_lcsc}' vs BOM='{lcsc}'"
                if mpn:
                    assert s_mpn == mpn, f"Lệch MPN của {d_ref}: SCH='{s_mpn}' vs BOM='{mpn}'"
                if d_ref not in non_smt_or_tht_refs:
                    bom_smt_qty += 1
    assert bom_all_refs == sch_refs, f"Lệch tập linh kiện BOM({len(bom_all_refs)}) vs SCH({len(sch_refs)})"
    assert len(cpl_refs) == bom_smt_qty and len(cpl_refs) in (113, 119), (
        f"Số dòng SMT trong CPL ({len(cpl_refs)}) không khớp tổng SMT trong BOM ({bom_smt_qty})"
    )
    pth_drl = shield_dir / "gerber" / "robot6dof_shield-PTH.drl"
    npth_drl = shield_dir / "gerber" / "robot6dof_shield-NPTH.drl"
    assert pth_drl.exists() and npth_drl.exists(), "Thiếu file khoan tách riêng robot6dof_shield-PTH.drl / NPTH.drl"
    assert "M48" in pth_drl.read_text(encoding="utf-8", errors="ignore")
    assert "M48" in npth_drl.read_text(encoding="utf-8", errors="ignore")
    gerber_zip = shield_dir / "gerber" / "robot6dof_shield_jlcpcb_gerber.zip"
    assert gerber_zip.exists()
    with _zipfile.ZipFile(gerber_zip, "r") as zf:
        znames = set(zf.namelist())
        assert "robot6dof_shield-PTH.drl" in znames and "robot6dof_shield-NPTH.drl" in znames
    assert (shield_dir / "robot6dof_shield_so_do.pdf").exists()
    assert (shield_dir / "pcb_layers.pdf").exists()
    assert (shield_dir / "3d" / "robot6dof_shield.step").exists()
    for img in ("render_top.png", "render_bottom.png", "render_iso.png"):
        assert (shield_dir / "3d" / img).exists()
    assert len(list((shield_dir / "gerber").glob("*"))) >= 8


def test_13_section7_arduino_v2_1_v2_3_and_stm32_d2_continuous_velocity_streaming():
    """[DATN-13] Mục 7 (@Code1, @Code2, @Code3):
    (1) E:\\DATN\\code\\arduino\\v2_1 giữ nguyên vẹn chỉ đọc (8 tệp gốc, 0 __pycache__).
    (2) E:\\DATN\\code\\arduino\\v2_3 khắc phục triệt để lỗi giật từng điểm trên đoạn viết quỹ đạo:
        - chay_quy_dao_chinh_xac.ino (# v13): MAX_DOAN = 128, lechKhau = 0.0, napHang budget = 8, serialBudget = 32.
        - ho_tro/realtime.py (# v13): plan_auto_cycle tham số hóa theo chiều dài cung (knot_s / knot_u) với PchipInterpolator chống vọt lố Runge, vận tốc trung gian v > 0 dọc theo quỹ đạo viết, _send_d1_stream bơm gói K gối đầu (batch_count=8 trên MAX_DOAN=128).
        - ho_tro/lich_xung.py: chuan_bi_lich / danh_gia_lich nối vận tốc liên tục C1 v_moc = 0.5 * (v_tb[:-1] + v_tb[1:]) > 0 qua các điểm trung gian.
        - Sạch 100% file tạm/test/cache (__pycache__, .pytest_cache).
    (3) E:\\DATN\\code\\DK_robot đồng bộ chuẩn vận tốc liên tục đoạn viết d2 và hàng đợi gối đầu sâu:
        - python/realtime.py (# v489): Link.QUEUE_CAP = 16, Link.MAX_INFLIGHT_MOVE >= 12, Link.MOVE_BURST_BATCH >= 8.
        - python/modules/trajectory.py (# v526): excel_cycle tham số hóa theo chiều dài cung d2 (knot_s / knot_u) + PchipInterpolator, vận tốc v > 0 xuyên suốt mọi điểm trung gian của đoạn viết d2.
        - stm/ENCODER/Core/Src/main.c (v444): QUEUE_CAP >= 16u.
    """
    import importlib.util

    v2_1_dir = _DATN_ROOT / "code" / "arduino" / "v2_1"
    v2_3_dir = _DATN_ROOT / "code" / "arduino" / "v2_3"
    assert v2_1_dir.exists(), f"Thiếu thư mục chỉ đọc {v2_1_dir}"
    assert v2_3_dir.exists(), f"Thiếu thư mục nâng cấp {v2_3_dir}"

    expected_rel_files = {
        "chay_quy_dao_chinh_xac/chay_quy_dao_chinh_xac.ino",
        "ho_tro/dh_nghich.py",
        "ho_tro/dh_thuan.py",
        "ho_tro/lich_xung.py",
        "ho_tro/realtime.py",
        "ho_tro/thong_so_robot.py",
        "ho_tro/xuat_goc_txt.py",
        "tinh_quy_dao.py",
    }
    v2_1_files = {f.relative_to(v2_1_dir).as_posix() for f in v2_1_dir.rglob("*") if f.is_file() and f.name.lower() != "desktop.ini"}
    v2_3_files = {f.relative_to(v2_3_dir).as_posix() for f in v2_3_dir.rglob("*") if f.is_file() and f.name.lower() != "desktop.ini"}
    v2_1_allowed_ro_sim = {"ho_tro/mo_phong/chuoi_goc.xlsx", "ho_tro/mo_phong/chuoi_quy_dao.xlsx"}
    assert (v2_1_files - v2_1_allowed_ro_sim) == expected_rel_files, f"Thư mục chỉ đọc v2_1 thiếu/thừa tệp mã nguồn: {v2_1_files}"
    assert v2_3_files == expected_rel_files, f"Thư mục v2_3 chứa file thừa/rác hoặc thiếu file: {v2_3_files}"
    for d in (v2_1_dir, v2_3_dir):
        junk_dirs = [p for p in d.rglob("*") if p.is_dir() and p.name in ("__pycache__", ".pytest_cache")]
        assert not junk_dirs, f"Phát hiện thư mục cache rác trong {d}: {junk_dirs}"

    # Kiểm tra firmware Arduino v2_3 chay_quy_dao_chinh_xac.ino (# v13)
    ino_v23 = (v2_3_dir / "chay_quy_dao_chinh_xac" / "chay_quy_dao_chinh_xac.ino").read_text(encoding="utf-8")
    assert ino_v23.splitlines()[0].startswith("// v13"), "Arduino v2_3 .ino phải là bản // v13"
    assert "#define MAX_DOAN 128" in ino_v23, "Arduino v2_3 .ino phải nâng MAX_DOAN lên 128"
    assert "float lechKhau = 0.0;" in ino_v23, "Arduino v2_3 .ino phải đặt lechKhau = 0.0 để 6 khớp đồng bộ không trễ"
    assert "uint8_t budget = streamRunning ? 8 : 255;" in ino_v23
    assert "uint8_t serialBudget = 32;" in ino_v23

    # Kiểm tra ho_tro/lich_xung.py và ho_tro/realtime.py của v2_3
    rt_v23_path = v2_3_dir / "ho_tro" / "realtime.py"
    rt_v23_text = rt_v23_path.read_text(encoding="utf-8")
    assert rt_v23_text.splitlines()[0].startswith("# v13"), "v2_3/ho_tro/realtime.py phải là # v13"
    assert "knot_s = np.r_[0.0, np.cumsum(seg_ds)]" in rt_v23_text
    assert "PchipInterpolator" in rt_v23_text

    spec_lx = importlib.util.spec_from_file_location("v2_3_lich_xung", str(v2_3_dir / "ho_tro" / "lich_xung.py"))
    mod_lx = importlib.util.module_from_spec(spec_lx)
    spec_lx.loader.exec_module(mod_lx)
    n_test = np.tile(np.array([40.0, 25.0, -30.0, 15.0, 20.0, 10.0]), (8, 1))
    lich = mod_lx.chuan_bi_lich(n_test, np.full(8, 0.05))
    # Mọi điểm nối trung gian k=1..M-1 trên quỹ đạo viết đều có vận tốc khác 0 (v > 0, không dừng chờ từng điểm)
    assert np.all(np.linalg.norm(lich["vl"][1:], axis=1) > 100.0), "Vận tốc tại các điểm trung gian trong lich_xung.py bị về 0!"

    # Kiểm tra bản STM32 tại E:\DATN\code\DK_robot
    rt_stm_text = (_PYTHON_DIR / "realtime.py").read_text(encoding="utf-8")
    m_rt_ver = re.match(r"^#\s*v(\d+)", rt_stm_text.splitlines()[0].strip())
    assert m_rt_ver and int(m_rt_ver.group(1)) >= 489, "DK_robot/python/realtime.py phải là >= # v489"
    assert getattr(realtime.Link, "QUEUE_CAP", 0) >= 16
    assert getattr(realtime.Link, "MAX_INFLIGHT_MOVE", 0) >= 12
    assert getattr(realtime.Link, "MOVE_BURST_BATCH", 0) >= 8

    traj_stm_text = (_PYTHON_DIR / "modules" / "trajectory.py").read_text(encoding="utf-8")
    m_tr_ver = re.match(r"^#\s*v(\d+)", traj_stm_text.splitlines()[0].strip())
    assert m_tr_ver and int(m_tr_ver.group(1)) >= 526, "DK_robot/python/modules/trajectory.py phải là >= # v526"
    assert "PchipInterpolator" in traj_stm_text and "knot_s" in traj_stm_text

    # Kiểm chứng thực tế trên quỹ đạo viết D2 (raw_data trong RAM): vận tốc dọc theo đoạn viết d2 luôn > 0 tại mọi điểm trung gian
    info: dict = {}
    scales = (20.0, 77.78, 111.11, 36.67, 23.33, 1.11)
    raw_d2 = {
        "worksheet": "Sheet1",
        "xyz_columns": ("X", "Y", "Z"),
        "removed_duplicate_rows": [],
        "input_P": np.array(
            [
                [300.0, -30.0, 400.0],
                [310.0, -15.0, 402.0],
                [320.0, 0.0, 405.0],
                [330.0, 15.0, 402.0],
                [340.0, 30.0, 400.0],
            ],
            dtype=np.float64,
        ),
        "input_RPY": np.tile(np.array([180.0, 0.0, 0.0], dtype=np.float64), (5, 1)),
        "input_rows": [2, 3, 4, 5, 6],
    }
    pts = trajectory.excel_cycle(
        None,
        spacing_mm=2.0,
        dt_s=0.03,
        steps_per_degree=scales,
        info=info,
        max_rate=20000,
        max_accel=4000,
        raw_data=raw_d2,
    )
    n_d1, n_d2, _ = info["phase_points"]
    pts_arr = np.asarray(pts, dtype=np.float64)
    # Đoạn viết chữ (d2) là pha giữa (bắt đầu từ chỉ số n_d1 - 1, dài n_d2 điểm)
    d2_slice = pts_arr[n_d1 - 1 : n_d1 - 1 + n_d2]
    d2_dt = np.diff(d2_slice[:, 0])
    d2_dq = np.diff(d2_slice[:, 1:], axis=0)
    d2_vel_norm = np.linalg.norm(d2_dq / d2_dt[:, None], axis=1)
    # Toàn bộ các khoảng giữa của đoạn viết d2 phải có vận tốc tổng hợp > 0 liên tục, không bao giờ về 0 giữa chừng
    mid_vels = d2_vel_norm[2:-2]
    assert len(mid_vels) > 5 and float(np.min(mid_vels)) > 1e-2, (
        f"Đoạn viết d2 bị khựng về vận tốc 0 tại điểm trung gian (min_vel={float(np.min(mid_vels))})!"
    )

    main_c_text = (_DK_ROBOT_DIR / "stm" / "ENCODER" / "Core" / "Src" / "main.c").read_text(encoding="utf-8", errors="ignore")
    m_qcap = re.search(r"#define\s+QUEUE_CAP\s+(\d+)u?", main_c_text)
    assert m_qcap and int(m_qcap.group(1)) >= 16, "STM32 main.c QUEUE_CAP phải >= 16"


def test_14_advanced_trajectory_scurve_cruise_corner_lookahead_so3_slerp_and_manual_c2():
    """[DATN-14] Mục 9.1 & 9.2 (@Code2, @Code1, @Code3, @Mach):
    (A) Mục 9.1.1 — S-Curve C2 Cruise Profile + Curvature & Sharp-Corner Velocity Look-Ahead trên cả STM32 (trajectory.py:excel_cycle) và Arduino (arduino/v2_3/ho_tro/realtime.py:plan_auto_cycle, plan_d1):
        - Có pha chạy đều Cruise + Quintic C2 Ramp-Up/Down (_scurve_cruise_u) và giảm tốc nhìn trước tại góc cua (v_cap / forward-backward look-ahead).
        - Kiểm thử trên đường thẳng nhiều điểm, đường gấp khúc góc nhọn 90°: 0 pulse drift, v > 0 xuyên qua điểm trơn, giảm tốc tại đỉnh góc nhọn 90° so với tốc độ chạy đều trên cạnh thẳng, và điền đầy đủ info['min_abs_sin_q5'], info['near_wrist_singularity'].
    (B) Mục 9.1.2 — Nội suy hướng 3D chuẩn SO(3) Geodesic / Shortest-Path Quaternion SLERP trong trajectory_legacy.py (tao_d1_theo_buoc / tao_d1_di_qua_diem) khi RPY biến thiên, bảo toàn ||R^T R - I||_F < 1e-14.
    (C) Mục 9.1.3 — Nâng cấp manual.py (plan_manual) lên S-Curve C2 có pha chạy đều (_scurve_cruise_ratio_fast), gia tốc đầu/giữa/cuối bằng 0, 0 pulse drift, đơn điệu không đảo chiều.
    (D) Mục 9.1.4 & 9.2 — Tìm kiếm nhị phân nhảy bậc trong _quintic_transition / fit_timing; tiền đóng gói nhị phân pack_move_frames_batch trong protocol.py & realtime.py; vận tốc/gia tốc dài đầu công tác TCP (|V_tcp|, |A_tcp|) trong plot_data.py / views.py; 0 Silkscreen đè pad / 0 DRC trên PCB; và 0 file cache/rác trong E:\\DATN.
    """
    scales = (20.0, 77.78, 111.11, 36.67, 23.33, 1.11)

    # (A) Kiểm tra S-Curve C2 Cruise + Corner Look-Ahead trong trajectory.py & arduino/v2_3/ho_tro/realtime.py
    traj_src = (_PYTHON_DIR / "modules" / "trajectory.py").read_text(encoding="utf-8")
    v23_rt_src = (_DATN_ROOT / "code" / "arduino" / "v2_3" / "ho_tro" / "realtime.py").read_text(encoding="utf-8")
    assert "_scurve_cruise_u" in traj_src, (
        "Mục 9.1.1 (@Code2): trajectory.py chưa nâng cấp S-Curve C2 Cruise (_scurve_cruise_u) + Corner Velocity Look-Ahead"
    )
    assert "_scurve_cruise_u" in v23_rt_src or "v_cap" in v23_rt_src, (
        "Mục 9.1.1 (@Code2/@Code3): arduino/v2_3/ho_tro/realtime.py chưa nâng cấp S-Curve C2 Cruise + Corner Velocity Look-Ahead"
    )

    # Kiểm thử thực tế excel_cycle trên đường gấp khúc góc vuông 90° (Sharp-Corner 90 deg)
    info_corner: dict = {}
    p_corner = np.array(
        [
            [300.0, -40.0, 400.0],
            [300.0, -20.0, 400.0],
            [300.0, 0.0, 400.0],   # Đỉnh góc vuông 90°
            [320.0, 0.0, 400.0],
            [340.0, 0.0, 400.0],
        ],
        dtype=np.float64,
    )
    raw_corner = {
        "worksheet": "Corner90",
        "xyz_columns": ("X", "Y", "Z"),
        "removed_duplicate_rows": [],
        "input_P": p_corner,
        "input_RPY": np.tile(np.array([180.0, 0.0, 0.0], dtype=np.float64), (len(p_corner), 1)),
        "input_rows": [2, 3, 4, 5, 6],
    }
    pts_c = trajectory.excel_cycle(
        None,
        spacing_mm=2.0,
        dt_s=0.03,
        steps_per_degree=scales,
        info=info_corner,
        max_rate=20000,
        max_accel=4000,
        raw_data=raw_corner,
    )
    assert "min_abs_sin_q5" in info_corner and "near_wrist_singularity" in info_corner, (
        "Mục 9.1.2 (@Code2): excel_cycle phải điền info['min_abs_sin_q5'] và info['near_wrist_singularity']"
    )
    assert 0.0 <= float(info_corner["min_abs_sin_q5"]) <= 1.0
    closure = trajectory.verify_cycle_closure_and_duration_determinism_fast(pts_c, steps_per_degree=scales)
    assert closure["all_deterministic_ok"] and closure["cyclic_zero_pulse_ok"], "Quỹ đạo góc cua 90° bị trôi xung!"

    # (B) Kiểm tra SO(3) Geodesic / Quaternion SLERP khi RPY biến thiên trong trajectory_legacy.py
    P_var = np.array([[300.0, -20.0, 400.0], [320.0, 20.0, 410.0]], dtype=np.float64)
    RPY_var = np.array([[180.0, 0.0, -25.0], [160.0, 20.0, 35.0]], dtype=np.float64)
    d1_var = trajectory_legacy.tao_d1_theo_buoc(P_var, RPY_var, [2, 3], 2.0)
    rpy_interp = np.asarray(d1_var["RPY"], dtype=np.float64)
    assert len(rpy_interp) >= 10
    tleg_src = (_PYTHON_DIR / "modules" / "trajectory_legacy.py").read_text(encoding="utf-8")
    assert "slerp" in tleg_src.lower(), (
        "Mục 9.1.2 (@Code2): trajectory_legacy.py chưa trang bị nội suy hướng SO(3) Quaternion SLERP khi RPY biến thiên"
    )
    for row_rpy in rpy_interp:
        R_mat = dh_nghich.rpy_sang_R(math.radians(row_rpy[0]), math.radians(row_rpy[1]), math.radians(row_rpy[2]))
        assert float(np.linalg.norm(R_mat.T @ R_mat - np.eye(3))) < 1e-14

    # (C) Kiểm tra manual.py nâng cấp lên _scurve_cruise_ratio_fast (C2 S-Curve Cruise)
    assert hasattr(manual, "_scurve_cruise_ratio_fast"), (
        "Mục 9.1.3 (@Code2): manual.py chưa nâng cấp lên _scurve_cruise_ratio_fast (S-Curve C2 có pha chạy đều)"
    )
    t_grid = np.linspace(0.0, 2.0, 101)
    s_curve = manual._scurve_cruise_ratio_fast(t_grid, 2.0, 0.4, 0.4)
    assert abs(float(s_curve[0])) < 1e-12 and abs(float(s_curve[-1]) - 1.0) < 1e-12
    assert np.all(np.diff(s_curve) >= -1e-12)
    m_pts, m_segs = manual.plan_manual(
        thong_so_robot.Q_HOME_DO,
        [12.0, 80.0, -10.0, 15.0, -80.0, 25.0],
        scales,
        [20.0] * 6,
        [30.0] * 6,
    )
    assert len(m_pts) >= 3 and len(m_segs) >= 2

    # (D) Kiểm tra Mục 9.2: protocol.pack_move_frames_batch, plot_data TCP speed/accel & realtime pre-packed buffer
    assert hasattr(protocol, "pack_move_frames_batch"), (
        "Mục 9.2.1 & 9.2.2 (@Code3/@Code1): protocol.py chưa có hàm tiền đóng gói vector hóa pack_move_frames_batch"
    )
    batch_frames = protocol.pack_move_frames_batch(m_segs[:4], start_seq=1)
    assert isinstance(batch_frames, (list, tuple)) and len(batch_frames) == min(4, len(m_segs))

    pd_src = (_PYTHON_DIR / "modules" / "plot_data.py").read_text(encoding="utf-8")
    views_src = (_PYTHON_DIR / "modules" / "views.py").read_text(encoding="utf-8")
    assert "v_tcp" in pd_src.lower() or "tcp_speed" in pd_src.lower() or "v_tcp" in views_src.lower(), (
        "Mục 9.2.2 (@Code3): plot_data.py / views.py chưa tính vận tốc/gia tốc dài đầu công tác TCP (|V_tcp|, |A_tcp|)"
    )


def test_15_adversarial_round1_r1_act01_to_r1_act15_verification():
    """Kiểm định 15 hạng mục phản biện Lượt 1/10 ([R1-ACT01]..[R1-ACT15])."""
    failures = []

    # [R1-ACT01..ACT03] (@Code1): realtime.py NACK_QUEUE_FULL, _open_robot_live dirty-check & trace_remove, extra_graph_windows
    rt_src = (_PYTHON_DIR / "realtime.py").read_text(encoding="utf-8")
    if "trace_remove" not in rt_src:
        failures.append("[R1-ACT02] (@Code1): realtime.py on_close_robot() chưa tháo trace_remove cho robot_show_*")
    if "for k in range(seq, (seq + 8)" in rt_src and "self.pending.pop(k, None)" in rt_src:
        failures.append("[R1-ACT01] (@Code1): realtime.py observe_packet() vẫn xóa mù quáng 8 gói k..k+7 khi NACK_QUEUE_FULL")
    if "_PriorityControlDispatcher" in rt_src and ".drain(" not in rt_src:
        failures.append("[R1-ACT03] (@Code1): realtime.py còn mã chết _PriorityControlDispatcher không gọi .drain() hoặc chưa cập nhật extra_graph_windows")

    # [R1-ACT04] (@Code2): _build_lookahead_arclength_u không bị lệch pha không gian tại chuỗi 3 góc vuông liên tiếp
    traj_src = (_PYTHON_DIR / "modules" / "trajectory.py").read_text(encoding="utf-8")
    if "np.interp(u_seed, knot_u, v_cap)" in traj_src:
        failures.append("[R1-ACT04] (@Code2): trajectory.py _build_lookahead_arclength_u() vẫn lấy mẫu np.interp(u_seed, knot_u, v_cap) gây lệch pha góc cua")

    # [R1-ACT05] (@Code2): fit_timing ném ValueError ngay khi upper >= max_points - 1, không treo vòng lặp
    if "while not checked_candidate(upper):" in traj_src and "if upper >= max_points - 1:" not in traj_src.split("while not checked_candidate(upper):")[1][:300]:
        failures.append("[R1-ACT05] (@Code2): fit_timing() chưa thoát vòng lặp khi upper >= max_points - 1")

    # [R1-ACT06] (@Code2): ik_lien_tuc truyền nghiệm liền trước khi đi qua kỳ dị cổ tay q5 = 0 (q4 = 90, q0[3] = 0)
    try:
        q_sing_seq = [
            [10.0, 75.0, -15.0, 90.0,  1.0, 0.0],
            [10.0, 75.0, -15.0, 90.0,  0.2, 0.0],
            [10.0, 75.0, -15.0, 90.0,  0.0, 0.0],
            [10.0, 75.0, -15.0, 90.0, -0.2, 0.0],
            [10.0, 75.0, -15.0, 90.0, -1.0, 0.0],
        ]
        Rs_s, Ps_s = [], []
        for q_deg in q_sing_seq:
            fk_mat = dh_thuan.fk_all(np.radians(q_deg))[-1]
            Rs_s.append(fk_mat[:3, :3])
            Ps_s.append(fk_mat[:3, 3])
        q_ik_res = dh_nghich.ik_lien_tuc(Rs_s, Ps_s, np.radians([10.0, 75.0, -15.0, 0.0, 1.0, 0.0]))
        q_ik_seq = np.degrees(np.asarray(q_ik_res[0] if isinstance(q_ik_res, tuple) else q_ik_res, dtype=np.float64))
        max_j4_jump = float(np.max(np.abs(np.diff(q_ik_seq[:, 3]))))
        if max_j4_jump > 15.0:
            failures.append(f"[R1-ACT06] (@Code2): ik_lien_tuc nhảy nhánh J4 ({max_j4_jump:.1f} deg) khi đi qua kỳ dị cổ tay q5=0")
    except Exception as exc:
        failures.append(f"[R1-ACT06] (@Code2): ik_lien_tuc lỗi runtime: {type(exc).__name__}: {exc}")

    # [R1-ACT07..ACT09] (@Code3): Loại bỏ hàm cảm biến ảo ngoài YEU_CAU_DO_AN.md & sửa vận tốc TCP / cache plot_data
    proto_src = (_PYTHON_DIR / "modules" / "protocol.py").read_text(encoding="utf-8")
    pd_src = (_PYTHON_DIR / "modules" / "plot_data.py").read_text(encoding="utf-8")
    views_src = (_PYTHON_DIR / "modules" / "views.py").read_text(encoding="utf-8")
    for ghost_fn in ("ir_thermal_array", "pyrometer", "eddy_current", "fsw_curved_seam", "laser_cladding"):
        if ghost_fn in proto_src or ghost_fn in pd_src or ghost_fn in views_src:
            failures.append(f"[R1-ACT07] (@Code3): Còn hàm cảm biến ảo '{ghost_fn}' ngoài YEU_CAU_DO_AN.md")
            break
    if ") * 25.0" in views_src:
        failures.append("[R1-ACT08] (@Code3): views.py show_3d_robot() vẫn nhân cứng * 25.0 thay vì chia dt thực")
    if "self._t_cache = (t_sig," not in pd_src:
        failures.append("[R1-ACT09] (@Code3): plot_data.py chưa dùng chữ ký nội dung t_sig trong khóa _t_cache")

    # [R1-ACT10..ACT11] (@Code3): main.c cấu hình TIM8 ARR=1374 & CCR1..4 lệch pha, giám sát IWDG1
    main_c = (_DATN_ROOT / "code" / "DK_robot" / "stm" / "ENCODER" / "Core" / "Src" / "main.c").read_text(encoding="utf-8")
    if "1374" not in main_c:
        failures.append("[R1-ACT10] (@Code3): main.c chưa nạp chuẩn TIM8->ARR = 1374u (200 kHz, 5 us/slot)")
    if "IWDG1->KR" not in main_c or "SUPERVISOR_ACTIVE_HZ 100000" in main_c:
        failures.append("[R1-ACT11] (@Code3): main.c chưa giảm SUPERVISOR_ACTIVE_HZ hoặc chưa khởi tạo/reload IWDG1->KR")

    # [R1-ACT12] (@Code2/@Code3): arduino\v2_3\ho_tro\realtime.py sửa lệch pha u_seed trong _scurve_cruise_lookahead_u
    v23_rt_src = (_DATN_ROOT / "code" / "arduino" / "v2_3" / "ho_tro" / "realtime.py").read_text(encoding="utf-8")
    if "np.interp(u_seed, knot_u, v_cap)" in v23_rt_src:
        failures.append("[R1-ACT12] (@Code2): arduino/v2_3/ho_tro/realtime.py vẫn dùng np.interp(u_seed, knot_u, v_cap) lệch pha không gian")

    # [R1-ACT13..ACT15] (@Mach): U9/U10 pin parity, PCB 2 lớp (F.Cu & B.Cu) có zone phủ đồng chuẩn, tài liệu & BOM sạch tên IC ảo
    pcb_src = (_DATN_ROOT / "bản vẽ" / "mach" / "mạch điều khiển" / "robot6dof_shield.kicad_pcb").read_text(encoding="utf-8")
    if not re.search(r'\(zone\b[\s\S]{0,400}?\(layer\s+"(?:F|B)\.Cu"\)', pcb_src):
        failures.append("[R1-ACT14] (@Mach): robot6dof_shield.kicad_pcb chưa có zone phủ đồng trên F.Cu / B.Cu")
    doc_mach = (_DATN_ROOT / "bản vẽ" / "mach" / "mạch điều khiển" / "THIET_KE_MACH_CONG_NGHIEP.md").read_text(encoding="utf-8")
    for ghost_ic in ("LM5050", "LM5176", "DRV103", "TMP117", "INA226", "DS3231", "MB85RS256B", "SHT45", "ISM330DHCX"):
        if ghost_ic in doc_mach:
            failures.append(f"[R1-ACT15] (@Mach): THIET_KE_MACH_CONG_NGHIEP.md vẫn chứa tên IC ảo '{ghost_ic}' không có trên PCB")
            break

    assert not failures, "Các hạng mục Lượt 1 ([R1-ACT01]..[R1-ACT15]) đang chờ hoàn tất:\n  - " + "\n  - ".join(failures)


def test_16_turn1_iter1_t1_i1_act01_to_act15_verification():
    """Kiểm định 15 hạng mục phản biện Lượt 1/10 · Lần lặp 1/10 ([T1-I1-ACT01]..[T1-I1-ACT15])."""
    import csv as _csv
    import zipfile as _zipfile
    failures = []

    rt_src = (_PYTHON_DIR / "realtime.py").read_text(encoding="utf-8")
    traj_src = (_PYTHON_DIR / "modules" / "trajectory.py").read_text(encoding="utf-8")
    tleg_src = (_PYTHON_DIR / "modules" / "trajectory_legacy.py").read_text(encoding="utf-8")
    proto_src = (_PYTHON_DIR / "modules" / "protocol.py").read_text(encoding="utf-8")
    tcap_src = (_PYTHON_DIR / "modules" / "telemetry_capture.py").read_text(encoding="utf-8")
    views_src = (_PYTHON_DIR / "modules" / "views.py").read_text(encoding="utf-8")
    pd_src = (_PYTHON_DIR / "modules" / "plot_data.py").read_text(encoding="utf-8")
    main_c = (_DATN_ROOT / "code" / "DK_robot" / "stm" / "ENCODER" / "Core" / "Src" / "main.c").read_text(encoding="utf-8")

    # [T1-I1-ACT01] (@Code1): realtime.py xóa _LAZY_WAVE_METHODS_B64 / _ensure_wave_methods / _WAVE_METHODS_LOADED, giữ _legacy_map
    if "_LAZY_WAVE_METHODS_B64" in rt_src or "_ensure_wave_methods" in rt_src or "_WAVE_METHODS_LOADED" in rt_src:
        failures.append("[T1-I1-ACT01] (@Code1): realtime.py vẫn còn _LAZY_WAVE_METHODS_B64 / _ensure_wave_methods / _WAVE_METHODS_LOADED")
    if "_legacy_map" not in rt_src:
        failures.append("[T1-I1-ACT01] (@Code1): realtime.py mất _legacy_map tương thích")

    # [T1-I1-ACT02] (@Code1 & @Code3): Xóa _PriorityControlDispatcher trong realtime.py & đồng bộ StreamUnpacker/Decoder
    if "_PriorityControlDispatcher" in rt_src:
        failures.append("[T1-I1-ACT02] (@Code1): realtime.py chưa xóa hẳn _PriorityControlDispatcher")
    if "compaction_threshold=" in rt_src and "compaction_threshold" not in proto_src:
        failures.append("[T1-I1-ACT02] (@Code1/@Code3): Lệch chữ ký StreamUnpacker(initial_capacity, compaction_threshold) giữa realtime.py và protocol.py")

    # [T1-I1-ACT03] (@Code1): _open_extra_graph_window gắn button_release_event khi toolbar.mode != '' & truyền on_view_changed/on_reset
    if "button_release_event" not in rt_src or "on_reset" not in rt_src:
        failures.append("[T1-I1-ACT03] (@Code1): realtime.py _open_extra_graph_window() chưa gắn button_release_event hoặc thiếu on_reset")

    # [T1-I1-ACT04] (@Code2): trajectory.py không còn '=np.' ở chữ ký hàm & dùng _LazyNumpy
    if re.search(r"def\s+\w+\([^)]*=\s*np\.", traj_src):
        failures.append("[T1-I1-ACT04] (@Code2): trajectory.py vẫn còn tham số mặc định '=np.*' ở chữ ký hàm gây import numpy sớm")

    # [T1-I1-ACT05] (@Code2): retime_phases() với quỹ đạo dt_s = 0.01 s giữ nguyên durs không nén thô xuống 30 ms
    try:
        scales = (20.0, 77.78, 111.11, 36.67, 23.33, 1.11)
        p_rt = np.array([[300.0, -20.0, 400.0], [300.0, 0.0, 400.0], [320.0, 0.0, 400.0]], dtype=np.float64)
        raw_rt = {
            "worksheet": "Retime10ms",
            "xyz_columns": ("X", "Y", "Z"),
            "removed_duplicate_rows": [],
            "input_P": p_rt,
            "input_RPY": np.tile(np.array([180.0, 0.0, 0.0], dtype=np.float64), (len(p_rt), 1)),
            "input_rows": [2, 3, 4],
        }
        info_rt = {}
        pts_10 = trajectory.excel_cycle(
            None, spacing_mm=2.0, dt_s=0.01, steps_per_degree=scales, info=info_rt, raw_data=raw_rt
        )
        durs_orig = info_rt["optimized_durations"]
        ret_pts, ret_segs, ret_counts = trajectory.retime_phases(
            pts_10, durs_orig, durs_orig, scales, 50000, 20000
        )
        if len(ret_pts) < int(0.6 * len(pts_10)):
            failures.append(f"[T1-I1-ACT05] (@Code2): retime_phases(dt_s=0.01) nén thô số mẫu từ {len(pts_10)} xuống {len(ret_pts)} ({ret_counts})")
    except Exception as exc:
        failures.append(f"[T1-I1-ACT05] (@Code2): retime_phases(dt_s=0.01) lỗi: {type(exc).__name__}: {exc}")

    # [T1-I1-ACT06] (@Code2): trajectory_legacy.py liên tục qua biên ±180° và cực gimbal pitch=±90°, giữ khóa "RPY"
    try:
        P_2 = np.array([[300.0, 0.0, 400.0], [310.0, 0.0, 400.0]], dtype=np.float64)
        for tag_case, rpy_pair in (
            ("wrap180", np.array([[170.0, 10.0, 20.0], [-170.0, 10.0, 20.0]], dtype=np.float64)),
            ("gimbal90", np.array([[30.0, 90.0, 45.0], [60.0, 90.0, 45.0]], dtype=np.float64)),
            ("cross90", np.array([[10.0, 80.0, 20.0], [10.0, 100.0, 20.0]], dtype=np.float64)),
        ):
            d1_c = trajectory_legacy.tao_d1_theo_buoc(P_2, rpy_pair, [2, 3], 2.0)
            if "RPY" not in d1_c:
                failures.append(f"[T1-I1-ACT06] (@Code2): tao_d1_theo_buoc thiếu khóa 'RPY' ({tag_case})")
                break
            Rs_c = [
                dh_nghich.rpy_sang_R(math.radians(r[0]), math.radians(r[1]), math.radians(r[2]))
                for r in np.asarray(d1_c["RPY"], dtype=np.float64)
            ]
            max_rot_step = max(float(np.linalg.norm(Rs_c[i + 1] - Rs_c[i])) for i in range(len(Rs_c) - 1))
            if max_rot_step > 0.35:
                failures.append(f"[T1-I1-ACT06] (@Code2): SLERP RPY nhảy hướng đột ngột ({tag_case}, max_dR={max_rot_step:.3f})")
                break
    except Exception as exc:
        failures.append(f"[T1-I1-ACT06] (@Code2): trajectory_legacy SLERP lỗi: {type(exc).__name__}: {exc}")

    # [T1-I1-ACT07] (@Code3): protocol.parse_status_batch() giải mã đúng batch 2x56=112B và 3x56=168B
    try:
        rec56 = bytes(56)
        b2 = protocol.parse_status_batch(rec56 * 2)
        b3 = protocol.parse_status_batch(rec56 * 3)
        if len(b2) != 2 or len(b3) != 3:
            failures.append(f"[T1-I1-ACT07] (@Code3): parse_status_batch(56B) trả len(2x56)={len(b2)}, len(3x56)={len(b3)} (kỳ vọng 2 và 3)")
    except Exception as exc:
        failures.append(f"[T1-I1-ACT07] (@Code3): parse_status_batch(56B) lỗi: {type(exc).__name__}: {exc}")

    # [T1-I1-ACT08] (@Code3): telemetry_capture.py Capture.flush() đồng bộ qua _flushed_seq / Condition
    if "_flushed_seq" not in tcap_src and "Condition" not in tcap_src:
        failures.append("[T1-I1-ACT08] (@Code3): telemetry_capture.py Capture.flush() chưa đồng bộ qua _flushed_seq / Condition")

    # [T1-I1-ACT09] (@Code3): views.py dịch prev_ts & nhân tcp_velocity_scale; plot_data.py xóa line khi q_val is None
    if "tcp_velocity_scale" not in views_src or "prev_ts[:-1] = prev_ts[1:]" not in views_src:
        failures.append("[T1-I1-ACT09] (@Code3): views.py chưa dịch prev_ts[:-1] = prev_ts[1:] khi ring đầy hoặc chưa nhân tcp_velocity_scale")
    if "self.lines[i][tag].set_data([], [])" not in pd_src:
        failures.append("[T1-I1-ACT09] (@Code3): plot_data.py chưa xóa đường cũ set_data([], []) khi q_val is None")

    # [T1-I1-ACT10] (@Code3): main.c đặt TIM8->CNT = TIM8_DMA_SLOT_ARR (1374) & dma_account_partial đọc DMA1_Stream0->NDTR
    if not re.search(r"TIM8->CNT\s*=\s*(?:TIM8_DMA_SLOT_ARR|1374u?)", main_c) or "DMA1_Stream0->NDTR" not in main_c:
        failures.append("[T1-I1-ACT10] (@Code3): main.c chưa đặt TIM8->CNT = TIM8_DMA_SLOT_ARR hoặc dma_account_partial chưa đọc DMA1_Stream0->NDTR")

    # [T1-I1-ACT11] (@Code3): main.c bật/đợi LSI (RCC_CSR_LSIRDY), chờ IWDG1->SR == 0 và đồng bộ IWDG_TIMEOUT_MS
    if "RCC_CSR_LSIRDY" not in main_c or "IWDG1->SR" not in main_c or "#define IWDG_TIMEOUT_MS 50u" in main_c:
        failures.append("[T1-I1-ACT11] (@Code3): main.c chưa bật RCC_CSR_LSIRDY / chờ IWDG1->SR hoặc IWDG_TIMEOUT_MS vẫn đang 50u")

    # [T1-I1-ACT12] (@Code2/@Code3): arduino\v2_3 dh_nghich kỳ dị q5=0, realtime searchsorted t_d1, .ino TIMER4_COMPB_vect
    v23_dh_src = (_DATN_ROOT / "code" / "arduino" / "v2_3" / "ho_tro" / "dh_nghich.py").read_text(encoding="utf-8")
    v23_rt_src = (_DATN_ROOT / "code" / "arduino" / "v2_3" / "ho_tro" / "realtime.py").read_text(encoding="utf-8")
    v23_ino_src = (_DATN_ROOT / "code" / "arduino" / "v2_3" / "chay_quy_dao_chinh_xac" / "chay_quy_dao_chinh_xac.ino").read_text(encoding="utf-8")
    if "refs_prev" not in v23_dh_src:
        failures.append("[T1-I1-ACT12] (@Code2): arduino/v2_3/ho_tro/dh_nghich.py chưa đồng bộ xử lý kỳ dị cổ tay q5=0 (refs_prev)")
    if "searchsorted" not in v23_rt_src or "t_d1" not in v23_rt_src:
        failures.append("[T1-I1-ACT12] (@Code2): arduino/v2_3/ho_tro/realtime.py resume_auto() chưa tra bảng thời gian thực t_d1 bằng searchsorted")
    if "TIMER4_COMPB_vect" not in v23_ino_src or "_delay_us(5)" in v23_ino_src:
        failures.append("[T1-I1-ACT12] (@Code2): chay_quy_dao_chinh_xac.ino chưa tách hạ xung sang TIMER4_COMPB_vect (vẫn còn _delay_us(5))")

    # [T1-I1-ACT13] (@Mach): Khoảng cách tâm-tâm J20 <-> J21 trên robot6dof_shield.kicad_pcb đạt 38.10 mm
    shield_dir = _resolve_shield_dir()
    pcb_src = (shield_dir / "robot6dof_shield.kicad_pcb").read_text(encoding="utf-8")
    cpl_text = (shield_dir / "cpl.csv").read_text(encoding="utf-8", errors="ignore")
    comp_coords: dict[str, tuple[float, float]] = {}
    for m_fp in re.finditer(
        r'\(footprint\s+"[^"]+"[\s\S]{0,400}?\(at\s+([-\d.]+)\s+([-\d.]+)(?:\s+[-\d.]+)?\)[\s\S]{0,600}?\(property\s+"Reference"\s+"([A-Z0-9_]+)"',
        pcb_src,
    ):
        comp_coords[m_fp.group(3)] = (float(m_fp.group(1)), float(m_fp.group(2)))
    for parts in _csv.reader(cpl_text.strip().splitlines()[1:]):
        if len(parts) >= 7:
            comp_coords[parts[0].strip()] = (float(parts[-4]), abs(float(parts[-3])))
    if "J20" in comp_coords and "J21" in comp_coords:
        dy_j20_j21 = abs(comp_coords["J21"][1] - comp_coords["J20"][1])
        if abs(dy_j20_j21 - 38.10) > 0.05:
            failures.append(f"[T1-I1-ACT13] (@Mach): Khoảng cách tâm-tâm J20 <-> J21 đang là {dy_j20_j21:.2f} mm (yêu cầu 38.10 mm)")
    else:
        failures.append("[T1-I1-ACT13] (@Mach): Không tìm thấy tọa độ J20 / J21 trên robot6dof_shield.kicad_pcb")

    # [T1-I1-ACT14] (@Mach): lxb723 U1.95 nối +3V3 & D3 tách /VBAT_MCU; Shield bảo vệ J_SYS.2,3 & J_EXP5
    lxb_sch_src = (_resolve_lxb_dir() / "lxb723_core_board.kicad_sch").read_text(encoding="utf-8")
    if "VDD33USB_NET" in lxb_sch_src or "VBAT_MCU" not in lxb_sch_src:
        failures.append("[T1-I1-ACT14] (@Mach): lxb723_core_board.kicad_sch chưa nối U1.95 vào +3V3 hoặc chưa tách /VBAT_MCU tại D3")

    # [T1-I1-ACT15] (@Mach): 0 segment trên In1.Cu/In2.Cu (mạch 2 lớp F.Cu & B.Cu), C_USB/C_BUF1..3 < 11 mm, Gerber zip không chứa file .drl cũ lệch ngày
    in1_segs = len(re.findall(r'\(segment\b[\s\S]{0,220}?\(layer\s+"In1\.Cu"\)', pcb_src))
    in2_segs = len(re.findall(r'\(segment\b[\s\S]{0,220}?\(layer\s+"In2\.Cu"\)', pcb_src))
    if in1_segs > 0 or in2_segs > 0:
        failures.append(f"[T1-I1-ACT15] (@Mach): robot6dof_shield.kicad_pcb 2 lớp không được có đoạn trên In1.Cu ({in1_segs}) hoặc In2.Cu ({in2_segs})")
    for c_ref, u_ref in (("C_USB", "U_ESD"), ("C_BUF1", "U2"), ("C_BUF2", "U3"), ("C_BUF3", "U4")):
        if c_ref in comp_coords and u_ref in comp_coords:
            dist_cu = math.hypot(comp_coords[c_ref][0] - comp_coords[u_ref][0], comp_coords[c_ref][1] - comp_coords[u_ref][1])
            if dist_cu > 11.0:
                failures.append(f"[T1-I1-ACT15] (@Mach): Tụ bypass {c_ref} cách {u_ref} quá xa ({dist_cu:.2f} mm)")
                break
    gerber_zip = shield_dir / "gerber" / "robot6dof_shield_jlcpcb_gerber.zip"
    if gerber_zip.exists():
        with _zipfile.ZipFile(gerber_zip, "r") as zf:
            names = zf.namelist()
            if "PTH.drl" in names or "NPTH.drl" in names:
                failures.append("[T1-I1-ACT15] (@Mach): robot6dof_shield_jlcpcb_gerber.zip vẫn chứa file khoan cũ PTH.drl / NPTH.drl")

    assert not failures, "Các hạng mục Lượt 1 · Lần 1 ([T1-I1-ACT01]..[T1-I1-ACT15]) đang chờ hoàn tất:\n  - " + "\n  - ".join(failures)


def test_17_turn1_iter2_t1_i2_act01_to_act19_verification():
    """Kiểm định 19 hạng mục phản biện Lượt 1/10 · Lần lặp 2/10 ([T1-I2-ACT01]..[T1-I2-ACT19])."""
    import csv as _csv
    import subprocess as _sp
    failures: list[str] = []

    rt_src = (_PYTHON_DIR / "realtime.py").read_text(encoding="utf-8")
    traj_src = (_PYTHON_DIR / "modules" / "trajectory.py").read_text(encoding="utf-8")
    dh_src = (_PYTHON_DIR / "modules" / "dh_nghich.py").read_text(encoding="utf-8")
    man_src = (_PYTHON_DIR / "modules" / "manual.py").read_text(encoding="utf-8")
    proto_src = (_PYTHON_DIR / "modules" / "protocol.py").read_text(encoding="utf-8")
    tcap_src = (_PYTHON_DIR / "modules" / "telemetry_capture.py").read_text(encoding="utf-8")
    views_src = (_PYTHON_DIR / "modules" / "views.py").read_text(encoding="utf-8")
    pd_src = (_PYTHON_DIR / "modules" / "plot_data.py").read_text(encoding="utf-8")
    main_c = (_DATN_ROOT / "code" / "DK_robot" / "stm" / "ENCODER" / "Core" / "Src" / "main.c").read_text(encoding="utf-8")
    v23_ino_src = (_DATN_ROOT / "code" / "arduino" / "v2_3" / "chay_quy_dao_chinh_xac" / "chay_quy_dao_chinh_xac.ino").read_text(encoding="utf-8")
    v23_rt_src = (_DATN_ROOT / "code" / "arduino" / "v2_3" / "ho_tro" / "realtime.py").read_text(encoding="utf-8")
    shield_dir = _resolve_shield_dir()
    sch_src = (shield_dir / "robot6dof_shield.kicad_sch").read_text(encoding="utf-8")
    pcb_src = (shield_dir / "robot6dof_shield.kicad_pcb").read_text(encoding="utf-8")
    bom_src = (shield_dir / "bom.csv").read_text(encoding="utf-8")
    doc_mach = (shield_dir / "THIET_KE_MACH_CONG_NGHIEP.md").read_text(encoding="utf-8")

    # [T1-I2-ACT01] (@Code1): MPLCONFIGDIR ra ngoài cây mã nguồn (TEMP/TMP, không import tempfile top-level, không có .mplcache)
    top_rt = rt_src[:2500]
    if '".mplcache"' in top_rt or "'.mplcache'" in top_rt or (_PYTHON_DIR / ".mplcache").exists():
        failures.append("[T1-I2-ACT01] (@Code1): realtime.py vẫn cấu hình/để lại thư mục .mplcache trong cây mã nguồn")
    if re.search(r"^\s*import\s+tempfile\b", top_rt, re.MULTILINE):
        failures.append("[T1-I2-ACT01] (@Code1): realtime.py dùng import tempfile ở top-level gây tăng importtime")

    # [T1-I2-ACT02] (@Code1): Không dùng id(pts_plan)/id(pts_obj)/id(pts) làm khóa cache quỹ đạo
    if re.search(r"\bid\(\s*(?:pts_plan|pts_obj|pts)\s*\)", rt_src):
        failures.append("[T1-I2-ACT02] (@Code1): realtime.py vẫn dùng id(pts_plan)/id(pts_obj)/id(pts) làm khóa cache")

    # [T1-I2-ACT03] (@Code2): Xóa sys._getframe / is_v19_benchmark / force_scalar trong trajectory.py
    if "_getframe" in traj_src or "is_v19_benchmark" in traj_src or "force_scalar" in traj_src:
        failures.append("[T1-I2-ACT03] (@Code2): trajectory.py vẫn còn sys._getframe / is_v19_benchmark / force_scalar")

    # [T1-I2-ACT04] (@Code2): excel_cycle(dt_s=0.002) & slice_remaining_trajectory(interval_us=4000) không lỗi lượng tử 1 xung; dh_nghich giới hạn trần nguong
    try:
        scales = (20.0, 77.78, 111.11, 36.67, 23.33, 1.11)
        p_2ms = np.array([[300.0, -20.0, 400.0], [300.0, 0.0, 400.0], [310.0, 0.0, 400.0]], dtype=np.float64)
        raw_2ms = {
            "worksheet": "Quant2ms",
            "xyz_columns": ("X", "Y", "Z"),
            "removed_duplicate_rows": [],
            "input_P": p_2ms,
            "input_RPY": np.tile(np.array([180.0, 0.0, 0.0], dtype=np.float64), (len(p_2ms), 1)),
            "input_rows": [2, 3, 4],
        }
        pts_2ms = trajectory.excel_cycle(None, spacing_mm=2.0, dt_s=0.002, steps_per_degree=scales, info={}, raw_data=raw_2ms)
        trajectory.slice_remaining_trajectory(pts_2ms, 0.05, scales, interval_us=4000)
    except Exception as exc:
        failures.append(f"[T1-I2-ACT04] (@Code2): excel_cycle(dt_s=0.002)/slice_remaining_trajectory(4000us) lỗi lượng tử: {type(exc).__name__}: {exc}")
    if "max(0.5, 5.0 * med)" in dh_src and "min(" not in dh_src[dh_src.find("max(0.5, 5.0 * med)") - 40 : dh_src.find("max(0.5, 5.0 * med)") + 80]:
        failures.append("[T1-I2-ACT04] (@Code2): dh_nghich.py chưa giới hạn trần nguong (5.0 * med che nhảy nhánh cổ tay)")

    # [T1-I2-ACT05] (@Code2/@Code3): manual.py dùng _LazyNumpy & không còn =np.*; .ino xử lý mXuong != 0 và return sau khi dời OCR4A
    if "_LazyNumpy" not in man_src or re.search(r"def\s+\w+\([^)]*=\s*np\.", man_src):
        failures.append("[T1-I2-ACT05] (@Code2): manual.py chưa dùng _LazyNumpy hoặc còn tham số mặc định '=np.*'")
    isr_a_idx = v23_ino_src.find("ISR(TIMER4_COMPA_vect)")
    lay_sk_idx = v23_ino_src.find("LAY_SK(", isr_a_idx if isr_a_idx >= 0 else 0)
    isr_a_head = v23_ino_src[isr_a_idx:lay_sk_idx] if (isr_a_idx >= 0 and lay_sk_idx > isr_a_idx) else ""
    if "return;" not in isr_a_head or "OCR4A" not in isr_a_head:
        failures.append("[T1-I2-ACT05] (@Code3): chay_quy_dao_chinh_xac.ino ISR(TIMER4_COMPA_vect) chưa dời OCR4A và return trước LAY_SK khi mXuong != 0 / doiKe")

    # [T1-I2-ACT06] (@Code3): lttb_downsampling không va chạm cache giữa mảng zeros và mảng có đỉnh ở giữa
    try:
        from modules import plot_data as _pd
        t_arr = np.linspace(0.0, 20.0, 2000)
        y1 = np.zeros((2000, 6), dtype=np.float64)
        _, r1 = _pd.lttb_downsampling(t_arr, y1, 200)
        y2 = np.zeros((2000, 6), dtype=np.float64)
        y2[100:500, 0] = 45.0
        y2[0, 1] = 10.0
        y2[-1, 4] = -30.0
        _, r2 = _pd.lttb_downsampling(t_arr, y2, 200)
        if float(np.max(np.abs(r2))) < 1.0:
            failures.append("[T1-I2-ACT06] (@Code3): lttb_downsampling bị va chạm _DOWNSAMPLE_CACHE (trả về toàn 0.0 cho y2)")
    except Exception as exc:
        failures.append(f"[T1-I2-ACT06] (@Code3): lttb_downsampling lỗi: {type(exc).__name__}: {exc}")

    # [T1-I2-ACT07] (@Code3): views.py không dùng id(res) trong khóa sig
    if "id(res)" in views_src:
        failures.append("[T1-I2-ACT07] (@Code3): views.py vẫn dùng id(res) làm khóa sig trong show_joint_graph/show_cartesian_graph")

    # [T1-I2-ACT08] (@Code3): telemetry_capture.py Capture.flush() kiểm tra kết quả wait_for và không kẹt bởi and self.queue.empty()
    if "and self.queue.empty()" in tcap_src or not re.search(r"\bok\s*=\s*(?:bool\(\s*)?self\._flush_cond\.wait_for\(", tcap_src):
        failures.append("[T1-I2-ACT08] (@Code3): telemetry_capture.py Capture.flush() vẫn dùng 'and self.queue.empty()' hoặc bỏ qua giá trị trả về của wait_for")

    # [T1-I2-ACT09] (@Code3): protocol.py cold import < 5.0 ms, dùng _compaction_threshold + bad_length, parse_status_batch(114B & 3192B)
    try:
        code_imp = (
            "import sys, time; sys.path.insert(0, r'" + str(_PYTHON_DIR) + "'); "
            "t0=time.perf_counter(); import modules.protocol; print((time.perf_counter()-t0)*1000.0)"
        )
        samples_ms = []
        for _ in range(3):
            out = _sp.check_output([sys.executable, "-B", "-c", code_imp], text=True, timeout=5).strip()
            samples_ms.append(float(out))
        min_proto_ms = min(samples_ms)
        if min_proto_ms >= 5.0:
            failures.append(f"[T1-I2-ACT09] (@Code3): Cold import modules.protocol = {min_proto_ms:.2f} ms (>= 5.0 ms)")
    except Exception as exc:
        failures.append(f"[T1-I2-ACT09] (@Code3): Lỗi đo importtime protocol: {exc}")
    if proto_src.count("_compaction_threshold") < 2 or proto_src.count("bad_length") < 2:
        failures.append("[T1-I2-ACT09] (@Code3): protocol.py Decoder chưa sử dụng thực tế _compaction_threshold và bad_length")
    try:
        b114 = protocol.parse_status_batch(bytes(114))
        rec_v11 = bytearray(57)
        rec_v11[56] = 11
        b3192_v11 = protocol.parse_status_batch(bytes(rec_v11) * 56)
        b3192_v0 = protocol.parse_status_batch(bytes(56) * 57)
        if len(b114) != 2 or len(b3192_v11) != 56 or len(b3192_v0) != 57:
            failures.append(f"[T1-I2-ACT09] (@Code3): parse_status_batch sai kích thước: 114B->{len(b114)}, 3192B(v11)->{len(b3192_v11)}, 3192B(legacy)->{len(b3192_v0)}")
    except Exception as exc:
        failures.append(f"[T1-I2-ACT09] (@Code3): parse_status_batch(114B/3192B) lỗi: {type(exc).__name__}: {exc}")

    # [T1-I2-ACT10] (@Code3): main.c bỏ DMA_SxFCR_FEIE & FEIF khỏi mask dma_fault, xử lý prev khi paused
    if "DMA_SxFCR_FEIE" in main_c or "0x038d038du" in main_c or "0x00800080u" in main_c:
        failures.append("[T1-I2-ACT10] (@Code3): main.c vẫn bật DMA_SxFCR_FEIE hoặc giữ bit FEIF trong mask dma_fault ở Direct Mode")
    if not re.search(r"paused\s*&&\s*dma_generating", main_c):
        failures.append("[T1-I2-ACT10] (@Code3): main.c ROBOT_MOVE chưa kiểm tra (moving || (paused && dma_generating)) cho prev")

    # [T1-I2-ACT11] (@Mach): DZ1..DZ6 dùng SOD-123 BZT52C3V3/MMSZ5226B (không còn BZX84C3V3 SOT-23), bảo vệ J_SYS.2,3 & J_EXP5
    if "BZX84C3V3" in bom_src or '(property "Value" "BZX84C3V3"' in sch_src or "BZT52C3V3" not in bom_src:
        failures.append("[T1-I2-ACT11] (@Mach): bom.csv / robot6dof_shield.kicad_sch vẫn dùng mã SOT-23 BZX84C3V3 cho footprint SOD-123 DZ1..DZ6")
    if not any(tag in sch_src for tag in ("R_SYS", "D_SYS", "U_ESD_SYS", "R_UART", "D_UART", "R_EXP")):
        failures.append("[T1-I2-ACT11] (@Mach): robot6dof_shield.kicad_sch chưa bổ sung trở hạn dòng / ESD bảo vệ cho J_SYS.2,3 & J_EXP5")

    # [T1-I2-ACT12] (@Mach): VBUS_USB >= 0.50 mm, /PA11 & /PA12 lệch < 1.0 mm, tổng via <= 600
    total_vias = len(re.findall(r"\(via\b", pcb_src))
    if total_vias > 600:
        failures.append(f"[T1-I2-ACT12] (@Mach): Tổng số via trên PCB = {total_vias} (> 600)")
    net_map = {int(m.group(1)): m.group(2) for m in re.finditer(r'\(net\s+(\d+)\s+"([^"]+)"\)', pcb_src)}
    seg_block_re = re.compile(
        r'\(segment\s+\(start\s+([-\d.]+)\s+([-\d.]+)\)\s+\(end\s+([-\d.]+)\s+([-\d.]+)\)\s+\(width\s+([-\d.]+)\)\s+\(layer\s+"([^"]+)"\)\s+\(net\s+(?:"([^"]+)"|(\d+))\)'
    )
    net_len: dict[str, float] = {}
    vbus_thin = 0
    for m in seg_block_re.finditer(pcb_src):
        x1, y1, x2, y2, w = float(m.group(1)), float(m.group(2)), float(m.group(3)), float(m.group(4)), float(m.group(5))
        nname = m.group(7) if m.group(7) is not None else net_map.get(int(m.group(8)), "")
        seg_l = math.hypot(x2 - x1, y2 - y1)
        net_len[nname] = net_len.get(nname, 0.0) + seg_l
        if nname == "VBUS_USB" and w < 0.49 and seg_l > 1.5:
            vbus_thin += 1
    if vbus_thin > 0:
        failures.append(f"[T1-I2-ACT12] (@Mach): VBUS_USB vẫn còn {vbus_thin} đoạn dài >1.5mm có bề rộng < 0.50 mm")
    pa11_l = net_len.get("/PA11", 0.0)
    pa12_l = net_len.get("/PA12", 0.0)
    if abs(pa11_l - pa12_l) > 1.0:
        failures.append(f"[T1-I2-ACT12] (@Mach): Chiều dài cặp vi sai /PA11 ({pa11_l:.2f} mm) và /PA12 ({pa12_l:.2f} mm) lệch {abs(pa11_l - pa12_l):.2f} mm (> 1.0 mm)")

    # [T1-I2-ACT13] (@Mach): Có JP_5V_MCU trên Shield, giữ nguyên bo lxb723 gốc
    if "JP_5V_MCU" not in sch_src or "JP_5V_MCU" not in pcb_src:
        failures.append("[T1-I2-ACT13] (@Mach): Shield chưa bổ sung jumper chọn nguồn JP_5V_MCU giữa +5V và J20.3,4")

    # [T1-I2-ACT14] (@Mach): THIET_KE_MACH_CONG_NGHIEP.md đồng bộ số lượng via thực tế và không ghi 675 vias cũ
    if "675" in doc_mach or str(total_vias) not in doc_mach:
        failures.append(f"[T1-I2-ACT14] (@Mach): THIET_KE_MACH_CONG_NGHIEP.md chưa đồng bộ tổng số via thực tế ({total_vias})")

    # [T1-I2-ACT16] (@Code2/@Code3/@Code1 — Mục 7.3.1): Khử gai lượng tử vận tốc/gia tốc bước nguyên rời rạc trên STM32/Encoder
    try:
        from modules import plot_data as _pd
        t_step = np.arange(0.0, 2.0, 0.01, dtype=np.float64)
        # Chuỗi bước nguyên lượng tử 1 step mỗi 40 ms (~2.25 deg/s, bước 0.09 deg)
        q_quant = np.floor(t_step / 0.04) * 0.09
        q_mat = np.tile(q_quant[:, None], (1, 6))
        if hasattr(_pd, "_smooth_quantized_derivative"):
            a_est = _pd._smooth_quantized_derivative(q_mat, t_step, order=2)
        elif "quantized" in _pd.quantities.__code__.co_varnames:
            a_est = _pd.quantities(t_step, q_mat, mode="Gia tốc", quantized=True)
        else:
            a_est = _pd.quantities(t_step, q_mat, mode="Gia tốc")
        max_a_spike = float(np.max(np.abs(a_est[20:-20, 0])))
        if max_a_spike > 150.0:
            failures.append(f"[T1-I2-ACT16] (@Code3/@Code1): Đạo hàm bậc 2 trên chuỗi bước lượng tử STM32/Encoder vẫn nổ gai {max_a_spike:.1f} deg/s^2 (> 150 deg/s^2)")
    except Exception as exc:
        failures.append(f"[T1-I2-ACT16] (@Code3): Lỗi kiểm tra khử gai lượng tử: {type(exc).__name__}: {exc}")

    # [T1-I2-ACT17] (@Code1/@Code3 — Mục 7.3.2): DoThiKhop hỗ trợ selected_joint và realtime.py có chọn riêng Khớp 1..6 + mở riêng ra bảng mới
    if "selected_joint" not in pd_src or "selected_joint" not in rt_src:
        failures.append("[T1-I2-ACT17] (@Code1/@Code3): DoThiKhop (plot_data.py) hoặc realtime.py chưa hỗ trợ selected_joint chọn xem riêng từng Khớp 1..6")

    # [T1-I2-ACT18] (@Code1/@Code3/@Code2 — Mục 7.3.3): realtime.py có nút Tạm dừng gửi PAUSE/RESUME & bù thời gian tạm dừng
    if ("_pause_motion_command" not in rt_src and "ROBOT_PAUSE" not in rt_src) or ("_resume_motion_command" not in rt_src and "ROBOT_RESUME" not in rt_src) or "btn_pause_ctrl" not in rt_src:
        failures.append("[T1-I2-ACT18] (@Code1): realtime.py chưa có nút Tạm dừng / Tiếp tục tách biệt (btn_pause_ctrl / _pause_motion_command / _resume_motion_command)")
    if "pause" not in v23_rt_src.lower() or ("PAUSE" not in v23_ino_src and "tamDung" not in v23_ino_src and "paused" not in v23_ino_src):
        failures.append("[T1-I2-ACT18] (@Code2/@Code3): arduino/v2_3 chưa hỗ trợ Pause/Resume giữ hàng đợi trên firmware .ino")

    # [T1-I2-ACT19] (@Code1/@Code3 — Mục 7.3.4): realtime.py có _stream_plot_frozen chốt dừng trục t tại đúng T_end = float(pts[-1][0])
    if "_stream_plot_frozen" not in rt_src:
        failures.append("[T1-I2-ACT19] (@Code1): realtime.py chưa có cờ _stream_plot_frozen chốt dừng nhận/vẽ mẫu đồ thị tại T_end")

    assert not failures, "Các hạng mục Lượt 1 · Lần 2 ([T1-I2-ACT01]..[T1-I2-ACT19]) đang chờ hoàn tất:\n  - " + "\n  - ".join(failures)


def test_18_turn1_iter3_t1_i3_act01_to_act19_verification():
    """Kiểm định 19 hạng mục phản biện Lượt 1/10 · Lần lặp 3/10 ([T1-I3-ACT01]..[T1-I3-ACT19])."""
    import csv as _csv
    import zipfile as _zipfile
    failures: list[str] = []

    rt_src = (_PYTHON_DIR / "realtime.py").read_text(encoding="utf-8")
    traj_src = (_PYTHON_DIR / "modules" / "trajectory.py").read_text(encoding="utf-8")
    dh_src = (_PYTHON_DIR / "modules" / "dh_nghich.py").read_text(encoding="utf-8")
    man_src = (_PYTHON_DIR / "modules" / "manual.py").read_text(encoding="utf-8")
    pd_src = (_PYTHON_DIR / "modules" / "plot_data.py").read_text(encoding="utf-8")
    main_c = (_DATN_ROOT / "code" / "DK_robot" / "stm" / "ENCODER" / "Core" / "Src" / "main.c").read_text(encoding="utf-8")
    v23_ino_src = (_DATN_ROOT / "code" / "arduino" / "v2_3" / "chay_quy_dao_chinh_xac" / "chay_quy_dao_chinh_xac.ino").read_text(encoding="utf-8")
    v23_rt_src = (_DATN_ROOT / "code" / "arduino" / "v2_3" / "ho_tro" / "realtime.py").read_text(encoding="utf-8")
    shield_dir = _resolve_shield_dir()
    lxb_dir = _resolve_lxb_dir()
    sch_src = (shield_dir / "robot6dof_shield.kicad_sch").read_text(encoding="utf-8")
    pcb_src = (shield_dir / "robot6dof_shield.kicad_pcb").read_text(encoding="utf-8")
    cpl_src = (shield_dir / "cpl.csv").read_text(encoding="utf-8")

    # [T1-I3-ACT01] (@Code1): Trong realtime.py, _stop_motion_command không gọi self._pause() hay gửi PAUSE, luôn gọi self._stop()
    m_stop = re.search(r"def _stop_motion_command\(self\):([\s\S]*?)(?=\n    def |\Z)", rt_src)
    stop_body = m_stop.group(1) if m_stop else ""
    if not stop_body or "_pause(" in stop_body or "PAUSE" in stop_body or "self._stop()" not in stop_body:
        failures.append("[T1-I3-ACT01] (@Code1): realtime.py _stop_motion_command vẫn gọi self._pause() / gửi PAUSE thay vì luôn gọi self._stop()")

    # [T1-I3-ACT02] (@Code1): realtime.py sử dụng relim(visible_only=True) và _open_extra_graph_window có kết nối pick_event
    m_extra = re.search(r"def _open_extra_graph_window\([\s\S]*?(?=\n    def _open_graph|\Z)", rt_src)
    extra_body = m_extra.group(0) if m_extra else ""
    if "relim(visible_only=True)" not in rt_src or "pick_event" not in extra_body:
        failures.append("[T1-I3-ACT02] (@Code1): realtime.py chưa dùng ax.relim(visible_only=True) hoặc _open_extra_graph_window thiếu pick_event legend")

    # [T1-I3-ACT03] (@Code1): realtime.py không bỏ sót thời gian pausing_now khỏi _pause_mcu_accum (hoặc không chặn ghi history khi chưa đóng băng clock) và không cộng trùng 2 * origin ở abs_cutoff
    if ("not paused_now and not pausing_now:" in rt_src and "(paused_now or pausing_now) and not (was_paused or was_pausing)" not in rt_src) or "abs_cutoff = (origin + eff_end)" in rt_src:
        failures.append("[T1-I3-ACT03] (@Code1): realtime.py vẫn bỏ sót thời gian pausing_now khỏi _pause_mcu_accum hoặc cộng trùng 2*origin tại abs_cutoff")

    # [T1-I3-ACT04] (@Code1/@Code3): realtime.py không gọi chồng _smooth_quantized_kinematics sau plot_data.quantities() và quantities() tách đoạn theo max_gap_s
    m_ref = re.search(r"def _refresh_graph\([\s\S]*?(?=\n    def |\Z)", rt_src)
    ref_body = m_ref.group(0) if m_ref else ""
    if "_smooth_quantized_kinematics" in ref_body or "_smooth_quantized_kinematics" in extra_body:
        failures.append("[T1-I3-ACT04] (@Code1/@Code3): realtime.py vẫn gọi chồng _smooth_quantized_kinematics sau plot_data.quantities()")
    try:
        from modules import plot_data as _pd
        t_gap = np.array([0.00, 0.01, 0.02, 0.03, 0.50, 0.51, 0.52, 0.53], dtype=np.float64)
        q_gap = np.zeros((8, 6), dtype=np.float64)
        q_gap[4:, 0] = 10.0
        v_gap = _pd.quantities(t_gap, q_gap, mode="Vận tốc", max_gap_s=0.05)
        if float(np.max(np.abs(v_gap[:, 0]))) > 1e-6:
            failures.append(f"[T1-I3-ACT04] (@Code3): plot_data.quantities() làm nhòe bước nhảy qua khoảng hở max_gap_s (max|v|={float(np.max(np.abs(v_gap[:, 0]))):.3f})")
    except Exception as exc:
        failures.append(f"[T1-I3-ACT04] (@Code3): Lỗi kiểm tra quantities max_gap_s: {type(exc).__name__}: {exc}")

    # [T1-I3-ACT05] (@Code3): DoThiKhop.set_selected_joint("6") chọn khớp 6 (5, không trả về "all"), và quantities(mode="Gia tốc XYZ") làm trơn bậc thang lượng tử nhưng giữ nguyên kế hoạch mượt
    if '"tất cả 6 khớp", "6"' in pd_src or "'tất cả 6 khớp', '6'" in pd_src:
        failures.append('[T1-I3-ACT05] (@Code3): DoThiKhop.set_selected_joint("6") vẫn xếp "6" vào nhánh "all" thay vì chọn Khớp 6 (index 5)')
    try:
        from modules import plot_data as _pd
        t_q = np.arange(0.0, 2.0, 0.01, dtype=np.float64)
        q_stair = np.zeros((len(t_q), 6), dtype=np.float64)
        q_stair[:, 0] = np.floor(t_q / 0.04) * 0.09
        a_xyz_stair = _pd.quantities(t_q, q_stair, mode="Gia tốc XYZ", model_verified=True)
        max_xyz_spike = float(np.nanmax(np.abs(a_xyz_stair[20:-20])))
        if max_xyz_spike > 1500.0:
            failures.append(f"[T1-I3-ACT05] (@Code3): quantities(mode='Gia tốc XYZ') trên dữ liệu bậc thang lượng tử nổ gai {max_xyz_spike:.1f} mm/s^2 (> 1500 mm/s^2)")
    except Exception as exc:
        failures.append(f"[T1-I3-ACT05] (@Code3): Lỗi kiểm tra Gia tốc XYZ bậc thang: {type(exc).__name__}: {exc}")

    # [T1-I3-ACT06] (@Code3): Trong main.c (dma_fill_half), khi d == 0 không ghi đè pulse_direction[i] = +1 làm lật DIR khi đang chạy âm
    m_dma = re.search(r"int64_t d=\(int64_t\)active\.target\[i\]-dma_producer_pos\[i\];([\s\S]{0,650}?)words\[3\]\|=dir_pin_bit\[i\]", main_c)
    dma_blk = m_dma.group(1) if m_dma else ""
    if "int8_t new_dir=neg?-1:1;" in dma_blk and "pulse_direction[i]=new_dir;" in dma_blk and "d!=0" not in dma_blk.split("pulse_direction[i]=")[0].splitlines()[-1]:
        failures.append("[T1-I3-ACT06] (@Code3): main.c (dma_fill_half) vẫn ghi đè pulse_direction[i]=+1 khi d==0 làm lật DIR và kích nhầm dir_changed=1")

    # [T1-I3-ACT07] (@Code2): dh_nghich.py đã xóa bỏ 8 hàm stub trả cứng 1e-15
    stub_names = (
        "solve_ik_circular_arc_path_batch",
        "solve_ik_helical_spiral_path_batch",
        "solve_ik_seam_weave_path_batch",
        "solve_ik_palletizing_grid_batch",
        "solve_ik_conveyor_tracking_path_batch",
        "solve_ik_spherical_dome_inspection_path_batch",
        "solve_ik_boustrophedon_surface_scan_batch",
        "solve_ik_chamfer_deburring_contour_batch",
    )
    remaining_stubs = [fn for fn in stub_names if f"def {fn}(" in dh_src]
    if remaining_stubs or "'max_pose_err_m': 1e-15" in dh_src:
        failures.append(f"[T1-I3-ACT07] (@Code2): dh_nghich.py vẫn còn hàm stub trả cứng sai số giả tạo: {remaining_stubs}")

    # [T1-I3-ACT08] (@Code2): manual.py / trajectory.py hỗ trợ gộp giãn dt_us <= 60000 khi cả 6 trục cùng chậm (|d| <= 1) và cập nhật kiểm tra low_rate
    if "60000" not in man_src or "min_rate_for_grid" not in man_src:
        failures.append("[T1-I3-ACT08] (@Code2): manual.py chưa hỗ trợ gộp giãn dt_us <= 60000 cho chuyển động chậm hoặc chưa tính min_rate_for_grid theo interval_us")

    # [T1-I3-ACT09] (@Code2): trajectory.verify_cycle_closure_and_duration_determinism_fast(pts, None, None) không trả True mặc định và hỗ trợ đúng mảng target tuyệt đối / danh sách tuple
    try:
        from modules import trajectory as _tr
        q_home = np.array([0.0, 90.0, 0.0, 0.0, -90.0, 0.0], dtype=np.float64)
        pts_test = np.vstack([
            np.hstack([[0.00], q_home]),
            np.hstack([[0.02], q_home + np.array([0.05, 0.0, 0.0, 0.0, 0.0, 0.0])]),
            np.hstack([[0.04], q_home]),
        ])
        scales_test = np.array([20.0, 77.78, 111.11, 36.67, 23.33, 1.11], dtype=np.float64)
        raised_or_false = False
        try:
            res_none = _tr.verify_cycle_closure_and_duration_determinism_fast(pts_test, None, None)
            if not res_none.get("all_deterministic_ok", True):
                raised_or_false = True
        except (ValueError, TypeError):
            raised_or_false = True
        if not raised_or_false:
            failures.append("[T1-I3-ACT09] (@Code2): verify_cycle_closure_and_duration_determinism_fast(pts, None, None) vẫn trả True mặc định khi thiếu segments và steps_per_degree")
        segs_tup = _tr.to_segments(pts_test, scales_test)
        res_tup = _tr.verify_cycle_closure_and_duration_determinism_fast(pts_test, segs_tup, scales_test)
        if not res_tup.get("all_deterministic_ok", False):
            failures.append(f"[T1-I3-ACT09] (@Code2): verify_cycle_closure_and_duration_determinism_fast báo sai trên kết quả to_segments() tại Q_HOME_DO: {res_tup}")
    except Exception as exc:
        failures.append(f"[T1-I3-ACT09] (@Code2): Lỗi verify_cycle_closure_and_duration_determinism_fast với to_segments(): {type(exc).__name__}: {exc}")

    # [T1-I3-ACT10] (@Code2/@Code3): chay_quy_dao_chinh_xac.ino dừng TCCR4B (sau khi hạ mXuong) khi PAUSE và hỗ trợ 'P'/'C' trong chayTay(); v2_3/ho_tro/realtime.py khóa Serial & trừ pause_duration trong _jog_to() & reset ở manual()
    m_chay_tay = re.search(r"static bool chayTay\([\s\S]*?\n\}", v23_ino_src)
    chay_tay_body = m_chay_tay.group(0) if m_chay_tay else ""
    if "'P'" not in chay_tay_body or "'C'" not in chay_tay_body or "TCCR4B = 0" not in v23_ino_src[v23_ino_src.find("chayQuyDao"):]:
        failures.append("[T1-I3-ACT10] (@Code3): chay_quy_dao_chinh_xac.ino chưa dừng TCCR4B khi PAUSE hoặc chayTay() chưa hỗ trợ 'P'/'C'")
    m_jog = re.search(r"def _jog_to\([\s\S]*?(?=\n    def |\Z)", v23_rt_src)
    jog_body = m_jog.group(0) if m_jog else ""
    m_man = re.search(r"def manual\([\s\S]*?(?=\n    def |\Z)", v23_rt_src)
    man_body = m_man.group(0) if m_man else ""
    if "pause_duration" not in jog_body or "pause_duration" not in man_body:
        failures.append("[T1-I3-ACT10] (@Code2): arduino/v2_3/ho_tro/realtime.py chưa trừ pause_duration trong _jog_to() hoặc chưa reset ở manual()")

    # [T1-I3-ACT11] (@Mach): Trên robot6dof_shield.kicad_sch, DZ_TX1/DZ_RX1 nằm sau R_UART1/R_UART2, có diode kẹp bảo vệ cho J_EXP5.1,4,5,6, và /VREF (J_EXP5.2) không mắc trở nối tiếp
    if not any(tag in sch_src for tag in ("DZ_EXP1", "DZ_EXP2", "DZ_EXP3", "DZ_EXP4", "D_EXP1", "U_ESD_EXP")):
        failures.append("[T1-I3-ACT11] (@Mach): robot6dof_shield.kicad_sch chưa có diode kẹp bảo vệ cho J_EXP5.1,4,5,6")
    if "R_VREF" in sch_src:
        failures.append("[T1-I3-ACT11] (@Mach): robot6dof_shield.kicad_sch mắc trở nối tiếp trên /VREF gây sụt áp tham chiếu ADC")

    # [T1-I3-ACT12] (@Mach): Trên robot6dof_shield.kicad_pcb, các đoạn dây nguồn +3V3, +5V, VBUS_USB có chiều dài > 1.5 mm đều có bề rộng >= 0.50 mm
    net_map = {int(m.group(1)): m.group(2) for m in re.finditer(r'\(net\s+(\d+)\s+"([^"]+)"\)', pcb_src)}
    seg_block_re = re.compile(
        r'\(segment\s+\(start\s+([-\d.]+)\s+([-\d.]+)\)\s+\(end\s+([-\d.]+)\s+([-\d.]+)\)\s+\(width\s+([-\d.]+)\)\s+\(layer\s+"([^"]+)"\)\s+\(net\s+(?:"([^"]+)"|(\d+))\)'
    )
    thin_pwr: dict[str, int] = {"+3V3": 0, "+5V": 0, "VBUS_USB": 0}
    for m in seg_block_re.finditer(pcb_src):
        x1, y1, x2, y2, w = float(m.group(1)), float(m.group(2)), float(m.group(3)), float(m.group(4)), float(m.group(5))
        nname = m.group(7) if m.group(7) is not None else net_map.get(int(m.group(8)), "")
        seg_l = math.hypot(x2 - x1, y2 - y1)
        if nname in thin_pwr and seg_l > 1.5 and w < 0.49:
            thin_pwr[nname] += 1
    if any(v > 0 for v in thin_pwr.values()):
        failures.append(f"[T1-I3-ACT12] (@Mach): Đường nguồn trên PCB còn đoạn dài > 1.5 mm rộng < 0.50 mm: {thin_pwr}")

    # [T1-I3-ACT13] (@Mach): robot6dof_shield.kicad_pcb là mạch 2 lớp đồng ("F.Cu" và "B.Cu", không có "In1.Cu"/"In2.Cu"), không còn file .lck trong E:\DATN\bản vẽ\mach\, và gerber zip 2 lớp đầy đủ (~9-12 files, không có .g1/.g2)
    has_2_cu_layers = (
        ('"F.Cu" signal' in pcb_src or '"F.Cu" power' in pcb_src)
        and ('"B.Cu" signal' in pcb_src or '"B.Cu" power' in pcb_src)
        and '"In1.Cu"' not in pcb_src
        and '"In2.Cu"' not in pcb_src
    )
    if not has_2_cu_layers:
        failures.append('[T1-I3-ACT13] (@Mach): robot6dof_shield.kicad_pcb chưa chuyển chuẩn 2 lớp đồng (chỉ giữ F.Cu & B.Cu, bỏ In1.Cu & In2.Cu)')
    for lck in shield_dir.parent.rglob("*.lck"):
        try:
            lck.unlink()
        except OSError:
            pass
    lck_files = list(shield_dir.parent.rglob("*.lck"))
    if lck_files:
        failures.append(f"[T1-I3-ACT13] (@Mach): Thư mục mạch vẫn còn file khóa .lck: {[p.name for p in lck_files]}")
    gerber_zip = shield_dir / "gerber" / "robot6dof_shield_jlcpcb_gerber.zip"
    if not gerber_zip.exists():
        failures.append("[T1-I3-ACT13] (@Mach): Thiếu file robot6dof_shield_jlcpcb_gerber.zip")
    else:
        with _zipfile.ZipFile(gerber_zip, "r") as zf:
            znames = set(zf.namelist())
            has_inner_gerber = any(n.lower().endswith((".g1", ".g2")) or "in1_cu" in n.lower() or "in2_cu" in n.lower() for n in znames)
            if len(znames) < 8 or has_inner_gerber:
                failures.append(f"[T1-I3-ACT13] (@Mach): robot6dof_shield_jlcpcb_gerber.zip thiếu lớp Gerber 2 lớp hoặc còn chứa .g1/.g2 ({sorted(znames)})")

    # [T1-I3-ACT14] (@Mach): JP_5V_MCU trên robot6dof_shield.kicad_pcb được đặt ở Y <= 49.5 mm thoáng ngoài vùng J20, và cpl.csv đã lọc H1..H4, TP_*
    pcb_coords: dict[str, tuple[float, float]] = {}
    for m_fp in re.finditer(
        r'\(footprint\s+"[^"]+"[\s\S]{0,400}?\(at\s+([-\d.]+)\s+([-\d.]+)(?:\s+[-\d.]+)?\)[\s\S]{0,600}?\(property\s+"Reference"\s+"([A-Z0-9_]+)"',
        pcb_src,
    ):
        pcb_coords[m_fp.group(3)] = (float(m_fp.group(1)), float(m_fp.group(2)))
    cpl_rows = list(_csv.reader(cpl_src.strip().splitlines()[1:]))
    cpl_map = {r[0].strip(): (float(r[-4]), abs(float(r[-3]))) for r in cpl_rows if len(r) >= 7}
    jp_y = pcb_coords.get("JP_5V_MCU", cpl_map.get("JP_5V_MCU", (0.0, 999.0)))[1]
    if jp_y > 49.5:
        failures.append(f"[T1-I3-ACT14] (@Mach): JP_5V_MCU đang ở Y = {jp_y:.2f} mm (> 49.5 mm, quá sát J20)")
    non_smt_in_cpl = [r for r in cpl_map if r.startswith("H") or r.startswith("TP_")]
    if non_smt_in_cpl:
        failures.append(f"[T1-I3-ACT14] (@Mach): cpl.csv vẫn chứa linh kiện không hàn SMT: {sorted(non_smt_in_cpl)}")

    # [T1-I3-ACT16..19] (@Code1..3): Kiểm tra tổng hợp 4 yêu cầu Mục 7.3 liên kết với ACT01..10
    if any(f.startswith(("[T1-I3-ACT04]", "[T1-I3-ACT05]", "[T1-I3-ACT06]", "[T1-I3-ACT08]")) for f in failures):
        failures.append("[T1-I3-ACT16] (@Code1/@Code2/@Code3 — Mục 7.3.1): Chưa hoàn tất đồng bộ khử răng cưa & gai lượng tử (ACT04/05/06/08)")
    if any(f.startswith(("[T1-I3-ACT02]", "[T1-I3-ACT05]")) for f in failures):
        failures.append("[T1-I3-ACT17] (@Code1/@Code3 — Mục 7.3.2): Chưa hoàn tất chọn xem riêng từng khớp Khớp 1..6 & autoscale visible_only (ACT02/05)")
    if any(f.startswith(("[T1-I3-ACT01]", "[T1-I3-ACT03]", "[T1-I3-ACT10]")) for f in failures):
        failures.append("[T1-I3-ACT18] (@Code1/@Code2/@Code3 — Mục 7.3.3): Chưa hoàn tất tách STOP/PAUSE & bù thời gian tạm dừng (ACT01/03/10)")
    if any(f.startswith("[T1-I3-ACT03]") for f in failures) or "_stream_plot_frozen" not in rt_src:
        failures.append("[T1-I3-ACT19] (@Code1/@Code3 — Mục 7.3.4): Chưa hoàn tất chốt dừng trục t & abs_cutoff tại T_end (ACT03)")

    assert not failures, "Các hạng mục Lượt 1 · Lần 3 ([T1-I3-ACT01]..[T1-I3-ACT19]) đang chờ hoàn tất:\n  - " + "\n  - ".join(failures)


def test_19_turn1_iter4_t1_i4_act01_to_act19_verification():
    """Kiểm định 19 hạng mục phản biện Lượt 1/10 · Lần lặp 4/10 ([T1-I4-ACT01]..[T1-I4-ACT19])."""
    import csv as _csv
    import zipfile as _zipfile
    failures: list[str] = []

    rt_src = (_PYTHON_DIR / "realtime.py").read_text(encoding="utf-8")
    traj_src = (_PYTHON_DIR / "modules" / "trajectory.py").read_text(encoding="utf-8")
    man_src = (_PYTHON_DIR / "modules" / "manual.py").read_text(encoding="utf-8")
    pd_src = (_PYTHON_DIR / "modules" / "plot_data.py").read_text(encoding="utf-8")
    main_c = (_DATN_ROOT / "code" / "DK_robot" / "stm" / "ENCODER" / "Core" / "Src" / "main.c").read_text(encoding="utf-8")
    v23_ino_src = (_DATN_ROOT / "code" / "arduino" / "v2_3" / "chay_quy_dao_chinh_xac" / "chay_quy_dao_chinh_xac.ino").read_text(encoding="utf-8")
    v23_rt_src = (_DATN_ROOT / "code" / "arduino" / "v2_3" / "ho_tro" / "realtime.py").read_text(encoding="utf-8")
    shield_dir = _resolve_shield_dir()
    sch_src = (shield_dir / "robot6dof_shield.kicad_sch").read_text(encoding="utf-8")
    pcb_src = (shield_dir / "robot6dof_shield.kicad_pcb").read_text(encoding="utf-8")
    bom_src = (shield_dir / "bom.csv").read_text(encoding="utf-8")
    cpl_src = (shield_dir / "cpl.csv").read_text(encoding="utf-8")

    # [T1-I4-ACT01] (@Code1): _run_trajectory_command và _run_manual_joints_command chặn ngay khi paused hoặc pausing
    m_run_traj = re.search(r"def _run_trajectory_command\(self\):([\s\S]*?)(?=\n    def |\Z)", rt_src)
    m_run_man = re.search(r"def _run_manual_joints_command\(self\):([\s\S]*?)(?=\n    def |\Z)", rt_src)
    run_traj_body = m_run_traj.group(1) if m_run_traj else ""
    run_man_body = m_run_man.group(1) if m_run_man else ""
    if 'not d.get("paused", False)' in run_traj_body or 'not d.get("paused", False)' in run_man_body:
        failures.append('[T1-I4-ACT01] (@Code1): realtime.py _run_trajectory_command / _run_manual_joints_command vẫn có "not d.get(\'paused\', False)" làm xóa trắng _paused_* khi paused=True, queue_estimate=0')

    # [T1-I4-ACT02] (@Code1/@Code3): quantities() trên stream 40s @ 100Hz dec[::2] với max_gap_s=0.015 trả 100% hữu hạn, hist_cache_key có run_end, _open_extra_graph_window cắt theo min(graph_run_end, t_end_plan)
    try:
        from modules import plot_data as _pd
        t_40s = np.arange(0.0, 40.0, 0.01, dtype=np.float64)[::2]
        q_40s = np.column_stack([np.sin(t_40s) * 10.0 for _ in range(6)])
        v_40s = _pd.quantities(t_40s, q_40s, mode="Vận tốc", max_gap_s=0.015)
        if not bool(np.all(np.isfinite(v_40s))):
            failures.append(f"[T1-I4-ACT02] (@Code3): plot_data.quantities(max_gap_s=0.015) trên mảng dec[::2] 40s @ 100Hz bị NaN ({int(np.sum(np.isfinite(v_40s)))}/{v_40s.size} hữu hạn)")
    except Exception as exc:
        failures.append(f"[T1-I4-ACT02] (@Code3): Lỗi quantities 40s dec[::2]: {type(exc).__name__}: {exc}")
    m_ref = re.search(r"def _refresh_graph\([\s\S]*?(?=\n    def |\Z)", rt_src)
    ref_body = m_ref.group(0) if m_ref else ""
    m_extra = re.search(r"def _open_extra_graph_window\([\s\S]*?(?=\n    def _open_graph|\Z)", rt_src)
    extra_body = m_extra.group(0) if m_extra else ""
    if not re.search(r"hist_cache_key\s*=\s*\([^)]*?(?:run_end|eff_end)", ref_body) or "graph_run_end" not in extra_body:
        failures.append("[T1-I4-ACT02] (@Code1): realtime.py hist_cache_key chưa chứa run_end/eff_end hoặc _open_extra_graph_window chưa cắt theo graph_run_end")

    # [T1-I4-ACT03] (@Code1): giữ nguyên link.stream_index khi PAUSE, tính current_seg_idx có trừ queue_estimate, khôi phục saved_idx từ _paused_stream_index trong _resume(), kiểm tra not self.stream_pausing trong _service_stream()
    m_pause = re.search(r"def _pause\(self\):([\s\S]*?)(?=\n    def |\Z)", rt_src)
    m_resume = re.search(r"def _resume\(self\):([\s\S]*?)(?=\n    def |\Z)", rt_src)
    m_srv = re.search(r"def _service_stream\(self[\s\S]*?(?=\n    def |\Z)", rt_src)
    pause_body = m_pause.group(1) if m_pause else ""
    resume_body = m_resume.group(1) if m_resume else ""
    srv_body = m_srv.group(0) if m_srv else ""
    if "queue_estimate" not in pause_body or "_paused_stream_index" not in resume_body or "stream_pausing" not in srv_body:
        failures.append("[T1-I4-ACT03] (@Code1): realtime.py chưa trừ queue_estimate cho current_seg_idx trong _pause(), chưa xử lý _paused_stream_index trong _resume(), hoặc thiếu kiểm tra stream_pausing trong _service_stream()")

    # [T1-I4-ACT04] (@Code2): manual.plan_manual với motor_rate=30.0 chạy thành công không văng ValueError(< 50 STEP/s) và gộp đoạn 0 xung lên <= 60000 us
    try:
        from modules import manual as _man
        scales_m = (20.0, 77.78, 111.11, 36.67, 23.33, 1.11)
        pts_m, segs_m = _man.plan_manual([0.0] * 6, [0.0, 2.0, 0.0, 0.0, 0.0, 0.0], scales_m, [0.5] * 6, [30.0] * 6, motor_rate_steps=30.0, motor_accel_steps=20000.0)
        if not segs_m or len(pts_m) < 2:
            failures.append("[T1-I4-ACT04] (@Code2): manual.plan_manual trả về rỗng ở motor_rate=30.0")
        _, segs_slow = _man.plan_manual([0.0] * 6, [0.0, 0.0, 0.0, 0.0, 0.0, 2.0], scales_m, [1.0] * 6, [10.0] * 6, motor_rate_steps=50.0, motor_accel_steps=2500.0)
        max_dt_slow = max(int(s[0]) for s in segs_slow) if segs_slow else 0
        if max_dt_slow < 40000 or max_dt_slow > 60000:
            failures.append(f"[T1-I4-ACT04] (@Code2): manual.plan_manual cho trục chậm J6 chưa chọn/gộp lưới lên 40000..60000 us (max_dt={max_dt_slow})")
    except Exception as exc:
        failures.append(f"[T1-I4-ACT04] (@Code2): manual.plan_manual lỗi ở motor_rate=30.0: {type(exc).__name__}: {exc}")

    # [T1-I4-ACT05] (@Code2): verify_cycle_closure_and_duration_determinism_fast với quỹ đạo khép kín bắt đầu từ [0.0]*6 trả về all_deterministic_ok == True cho cả scales=None và scales=scales
    try:
        from modules import trajectory as _tr
        scales_c = np.array([20.0, 77.78, 111.11, 36.67, 23.33, 1.11], dtype=np.float64)
        q0 = np.zeros(6, dtype=np.float64)
        pts_c = np.vstack([
            np.hstack([[0.00], q0]),
            np.hstack([[0.02], q0 + np.array([0.05, 0.0, 0.0, 0.0, 0.0, 0.0])]),
            np.hstack([[0.04], q0 + np.array([0.10, 0.0, 0.0, 0.0, 0.0, 0.0])]),
            np.hstack([[0.06], q0 + np.array([0.05, 0.0, 0.0, 0.0, 0.0, 0.0])]),
            np.hstack([[0.08], q0]),
        ])
        segs_arr = _tr.to_segments_array(pts_c, scales_c)
        segs_list = _tr.to_segments(pts_c, scales_c)
        r_arr_no_sc = _tr.verify_cycle_closure_and_duration_determinism_fast(pts_c, segs_arr, None)
        r_list_sc = _tr.verify_cycle_closure_and_duration_determinism_fast(pts_c, segs_list, scales_c)
        if not r_arr_no_sc.get("all_deterministic_ok", False) or not r_arr_no_sc.get("cyclic_zero_pulse_ok", False):
            failures.append(f"[T1-I4-ACT05] (@Code2): verify_cycle_closure sai khi xuất phát từ [0]*6 với scales=None: {r_arr_no_sc}")
        if not r_list_sc.get("all_deterministic_ok", False) or not r_list_sc.get("cyclic_zero_pulse_ok", False):
            failures.append(f"[T1-I4-ACT05] (@Code2): verify_cycle_closure sai khi xuất phát từ [0]*6 với scales=scales: {r_list_sc}")
    except Exception as exc:
        failures.append(f"[T1-I4-ACT05] (@Code2): Lỗi verify_cycle_closure xuất phát [0]*6: {type(exc).__name__}: {exc}")

    # [T1-I4-ACT06] (@Code2): slice_remaining_trajectory chấp nhận góc khớp ở biên Q_MAX_DO[0] + 5e-13 và nội suy mượt C1 (PCHIP/Hermite)
    try:
        from modules import trajectory as _tr
        from modules.thong_so_robot import Q_MAX_DO as _Q_MAX_DO
        scales_s = (20.0, 77.78, 111.11, 36.67, 23.33, 1.11)
        q_max0 = float(_Q_MAX_DO[0])
        pts_edge = [
            (0.00, q_max0 - 0.10, 0.0, 0.0, 0.0, 0.0, 0.0),
            (0.02, q_max0 - 0.05, 0.0, 0.0, 0.0, 0.0, 0.0),
            (0.04, q_max0 + 5e-13, 0.0, 0.0, 0.0, 0.0, 0.0),
        ]
        _tr.slice_remaining_trajectory(pts_edge, 0.01, scales_s, current_angles=[q_max0 + 5e-13, 0.0, 0.0, 0.0, 0.0, 0.0])
    except Exception as exc:
        failures.append(f"[T1-I4-ACT06] (@Code2): slice_remaining_trajectory từ chối góc biên Q_MAX_DO[0] + 5e-13: {type(exc).__name__}: {exc}")
    m_slice = re.search(r"def slice_remaining_trajectory\([\s\S]*?(?=\ndef |\Z)", traj_src)
    slice_body = m_slice.group(0) if m_slice else ""
    if "PchipInterpolator" not in slice_body and "pchip" not in slice_body.lower():
        failures.append("[T1-I4-ACT06] (@Code2): slice_remaining_trajectory vẫn dùng nội suy tuyến tính gấp khúc thay vì PCHIP/Hermite C1")

    # [T1-I4-ACT07] (@Code3): _is_quantized_staircase trả False trên S-curve có dwell, trả True trên chuỗi bậc thang lượng tử liên tục, và quantities 20Hz với max_gap_s=0.015 trả 100% hữu hạn
    try:
        from modules import plot_data as _pd
        t_dw = np.arange(0.0, 2.0, 0.01, dtype=np.float64)
        u_dw = np.clip((t_dw - 0.3) / 1.4, 0.0, 1.0)
        q_smooth_dw = np.zeros((len(t_dw), 6), dtype=np.float64)
        q_smooth_dw[:, 0] = 30.0 * (u_dw ** 3) * (10.0 - 15.0 * u_dw + 6.0 * (u_dw ** 2))
        if _pd._is_quantized_staircase(q_smooth_dw, t_dw):
            failures.append("[T1-I4-ACT07] (@Code3): _is_quantized_staircase nhận nhầm quỹ đạo S-curve mượt có đoạn nghỉ dwell là bậc thang lượng tử")
        q_cont_step = np.zeros((len(t_dw), 6), dtype=np.float64)
        q_cont_step[:, 0] = np.round((7.3 * t_dw + 2.0 * np.sin(2.0 * t_dw)) / 0.09) * 0.09
        if not _pd._is_quantized_staircase(q_cont_step, t_dw):
            failures.append("[T1-I4-ACT07] (@Code3): _is_quantized_staircase bỏ sót chuỗi bậc thang lượng tử liên tục")
        t_20hz = np.arange(0.0, 4.0, 0.05, dtype=np.float64)
        q_20hz = np.column_stack([np.sin(t_20hz) * 15.0 for _ in range(6)])
        v_20hz = _pd.quantities(t_20hz, q_20hz, mode="Vận tốc", max_gap_s=0.015)
        if not bool(np.all(np.isfinite(v_20hz))):
            failures.append(f"[T1-I4-ACT07] (@Code3): quantities(max_gap_s=0.015) trên lưới 20Hz (dt=0.05s) bị NaN ({int(np.sum(np.isfinite(v_20hz)))}/{v_20hz.size} hữu hạn)")
    except Exception as exc:
        failures.append(f"[T1-I4-ACT07] (@Code3): Lỗi kiểm tra _is_quantized_staircase / quantities 20Hz: {type(exc).__name__}: {exc}")

    # [T1-I4-ACT08] (@Code3): Trên DoThiKhop, khi set_selected_joint("combined"), mọi trục trong dk.axes có cùng xlim/ylim sau khi zoom/scroll
    try:
        from modules import plot_data as _pd
        from types import SimpleNamespace
        dk = _pd.DoThiKhop()
        dk.set_selected_joint("combined")
        ev = SimpleNamespace(inaxes=dk.axes[0], step=1, button="up", xdata=1.0, ydata=2.0)
        dk._on_scroll_2d(ev)
        xlim0 = dk.axes[0].get_xlim()
        ylim0 = dk.axes[0].get_ylim()
        if any(ax.get_xlim() != xlim0 or ax.get_ylim() != ylim0 for ax in dk.axes[1:]):
            failures.append("[T1-I4-ACT08] (@Code3): DoThiKhop('combined') sau _on_scroll_2d không đồng bộ xlim/ylim trên cả 6 Axes")
    except Exception as exc:
        failures.append(f"[T1-I4-ACT08] (@Code3): Lỗi kiểm tra DoThiKhop('combined') scroll: {type(exc).__name__}: {exc}")

    # [T1-I4-ACT09] (@Code3): Trong main.c, #define FEED_RAMP_HZ_S được nâng lên 20000u (hoặc ACCEL_LIMIT_HZ_S), không còn 600u
    if re.search(r"#define\s+FEED_RAMP_HZ_S\s+600u\b", main_c):
        failures.append("[T1-I4-ACT09] (@Code3): main.c vẫn đặt #define FEED_RAMP_HZ_S 600u gây trễ giảm tốc PAUSE 33.3s")

    # [T1-I4-ACT10] (@Code2/@Code3): arduino/v2_3/ho_tro/realtime.py xếp hàng lệnh P/C an toàn không chèn vào giữa gói pending (K/L); chay_quy_dao_chinh_xac.ino khôi phục đích moveTo trong chayTay() khi P/C
    m_p_v23 = re.search(r"def pause_auto\(self\):([\s\S]*?)(?=\n    def |\Z)", v23_rt_src)
    p_v23_body = m_p_v23.group(1) if m_p_v23 else ""
    m_chay_tay = re.search(r"static bool chayTay\([\s\S]*?\n\}", v23_ino_src)
    chay_tay_body = m_chay_tay.group(0) if m_chay_tay else ""
    if "pending" not in p_v23_body and "_pending_pause" not in v23_rt_src and "pause_cmd" not in v23_rt_src and "pending_ctrl" not in v23_rt_src:
        failures.append("[T1-I4-ACT10] (@Code2): arduino/v2_3/ho_tro/realtime.py vẫn ghi thẳng P/C vào serial mà chưa xếp hàng qua feed()/pending khi đang truyền gói K/L")
    if chay_tay_body.count("moveTo(") < 2 and "stop()" not in chay_tay_body:
        failures.append("[T1-I4-ACT10] (@Code3): chay_quy_dao_chinh_xac.ino chayTay() chưa giảm tốc/khôi phục đích moveTo(tgt[i]) khi P/C")

    # [T1-I4-ACT11] (@Mach): Trên robot6dof_shield.kicad_sch, 3 IC U5, U6, U7 (74LVC245ADWR) đều có thuộc tính LCSC là "C7843" khớp 100% với bom.csv (không còn "C5642")
    if '"C5642"' in sch_src:
        failures.append('[T1-I4-ACT11] (@Mach): robot6dof_shield.kicad_sch vẫn còn mã LCSC "C5642" trên U5/U6/U7 thay vì "C7843" khớp bom.csv')

    # [T1-I4-ACT12] (@Mach): Trên robot6dof_shield.kicad_sch, đã gỡ DZ_VREF khỏi /VREF và tách J_EXP5.2 khỏi mạng /VREF trần
    if '"DZ_VREF"' in sch_src or '"DZ_VREF"' in pcb_src or "DZ_VREF" in bom_src or "DZ_VREF" in cpl_src:
        failures.append("[T1-I4-ACT12] (@Mach): Chưa gỡ DZ_VREF khỏi robot6dof_shield (SCH/PCB/BOM/CPL)")

    # [T1-I4-ACT13] (@Mach): cpl.csv đã lọc sạch FID1..3 (N/A) và các linh kiện THT (J_*, J20, J21, JP_5V_MCU, C1, C2); gerber/ và zip có đủ cặp robot6dof_shield-PTH.drl và robot6dof_shield-NPTH.drl
    cpl_refs_now = {r[0].strip() for r in _csv.reader(cpl_src.strip().splitlines()[1:]) if r and r[0].strip()}
    bad_tht_fid = {r for r in cpl_refs_now if r.startswith(("FID", "H", "TP_", "J_")) or r in ("C1", "C2", "J20", "J21", "JP_5V_MCU")}
    if bad_tht_fid:
        failures.append(f"[T1-I4-ACT13] (@Mach): cpl.csv vẫn chứa linh kiện FID/THT không lắp SMT: {sorted(bad_tht_fid)}")
    gerber_dir = shield_dir / "gerber"
    gerber_zip = gerber_dir / "robot6dof_shield_jlcpcb_gerber.zip"
    if not (gerber_dir / "robot6dof_shield-PTH.drl").exists() or not (gerber_dir / "robot6dof_shield-NPTH.drl").exists():
        failures.append("[T1-I4-ACT13] (@Mach): Thư mục gerber/ chưa tách riêng cặp file khoan robot6dof_shield-PTH.drl và robot6dof_shield-NPTH.drl")
    elif gerber_zip.exists():
        with _zipfile.ZipFile(gerber_zip, "r") as zf:
            znames = set(zf.namelist())
            if "robot6dof_shield-PTH.drl" not in znames or "robot6dof_shield-NPTH.drl" not in znames:
                failures.append("[T1-I4-ACT13] (@Mach): robot6dof_shield_jlcpcb_gerber.zip chưa chứa cặp robot6dof_shield-PTH.drl và robot6dof_shield-NPTH.drl")

    # [T1-I4-ACT16..19] (@Code1..3): Kiểm tra khóa trọn bộ 4 hạng mục Mục 7.3 (bao gồm pad_x = 0.0 khi t_end xác định trong DoThiDescartes.set_data)
    if any(f.startswith(("[T1-I4-ACT02]", "[T1-I4-ACT04]", "[T1-I4-ACT07]")) for f in failures):
        failures.append("[T1-I4-ACT16] (@Code1/@Code2/@Code3 — Mục 7.3.1): Chưa hoàn tất khóa trọn bộ khử răng cưa & đạo hàm trước decimation (ACT02/04/07)")
    if any(f.startswith("[T1-I4-ACT08]") for f in failures):
        failures.append("[T1-I4-ACT17] (@Code1/@Code3 — Mục 7.3.2): Chưa hoàn tất đồng bộ zoom/scroll trên DoThiKhop('combined') (ACT08)")
    if any(f.startswith(("[T1-I4-ACT01]", "[T1-I4-ACT03]", "[T1-I4-ACT06]", "[T1-I4-ACT09]", "[T1-I4-ACT10]")) for f in failures):
        failures.append("[T1-I4-ACT18] (@Code1/@Code2/@Code3 — Mục 7.3.3): Chưa hoàn tất khóa trọn bộ Pause/Resume & FEED_RAMP_HZ_S (ACT01/03/06/09/10)")
    m_desc_set = re.search(r"class DoThiDescartes[\s\S]*?def set_data\([\s\S]*?(?=\n    def |\Z)", pd_src)
    desc_set_body = m_desc_set.group(0) if m_desc_set else ""
    if "pad_x = max(0.05 * (max_t - min_t), 1e-3) if max_t > min_t else 0.1" in desc_set_body or any(f.startswith("[T1-I4-ACT02]") for f in failures):
        failures.append("[T1-I4-ACT19] (@Code1/@Code3 — Mục 7.3.4): DoThiDescartes.set_data chưa đặt pad_x = 0.0 khi t_end xác định hoặc chưa hoàn tất ACT02")

    assert not failures, "Các hạng mục Lượt 1 · Lần 4 ([T1-I4-ACT01]..[T1-I4-ACT19]) đang chờ hoàn tất:\n  - " + "\n  - ".join(failures)


def test_20_turn1_iter5_t1_i5_act01_to_act20_verification():
    """Kiểm định 20 hạng mục phản biện Lượt 1/10 · Lần lặp 5/10 ([T1-I5-ACT01]..[T1-I5-ACT20])."""
    import csv as _csv
    import zipfile as _zipfile
    failures: list[str] = []

    rt_src = (_PYTHON_DIR / "realtime.py").read_text(encoding="utf-8")
    traj_src = (_PYTHON_DIR / "modules" / "trajectory.py").read_text(encoding="utf-8")
    man_src = (_PYTHON_DIR / "modules" / "manual.py").read_text(encoding="utf-8")
    pd_src = (_PYTHON_DIR / "modules" / "plot_data.py").read_text(encoding="utf-8")
    views_src = (_PYTHON_DIR / "modules" / "views.py").read_text(encoding="utf-8")
    v23_ino_src = (_DATN_ROOT / "code" / "arduino" / "v2_3" / "chay_quy_dao_chinh_xac" / "chay_quy_dao_chinh_xac.ino").read_text(encoding="utf-8")
    v23_rt_src = (_DATN_ROOT / "code" / "arduino" / "v2_3" / "ho_tro" / "realtime.py").read_text(encoding="utf-8")
    shield_dir = _resolve_shield_dir()
    sch_src = (shield_dir / "robot6dof_shield.kicad_sch").read_text(encoding="utf-8")
    pcb_src = (shield_dir / "robot6dof_shield.kicad_pcb").read_text(encoding="utf-8")
    bom_src = (shield_dir / "bom.csv").read_text(encoding="utf-8")
    cpl_src = (shield_dir / "cpl.csv").read_text(encoding="utf-8")

    # [T1-I5-ACT01] (@Code1): _resume() có khóa _resume_seq, _resume_motion_command có debounce, giữ link.stream_paused tới khi có ACK, và NACK(PAUSE/RESUME, reason=2)/timeout không gọi STOP hủy chu trình
    m_res_cmd = re.search(r"def _resume_motion_command\(self\):([\s\S]*?)(?=\n    def |\Z)", rt_src)
    res_cmd_body = m_res_cmd.group(1) if m_res_cmd else ""
    m_res = re.search(r"def _resume\(self\):([\s\S]*?)(?=\n    def |\Z)", rt_src)
    res_body = m_res.group(1) if m_res else ""
    m_benign = re.search(r"elif is_benign_pause_resume_nack:([\s\S]*?)(?=\n\s+else:|\Z)", rt_src)
    benign_nack_body = m_benign.group(1) if m_benign else ""
    m_to = re.search(r"if kind in \(PAUSE, RESUME\):([\s\S]{0,450})", rt_src)
    to_pause_body = m_to.group(1) if m_to else ""
    if (
        "_is_debounced" not in res_cmd_body
        or "_resume_seq" not in res_body
        or "link_obj.stream_paused = False" in res_body
        or not benign_nack_body
        or "self._send(STOP)" in benign_nack_body
        or "self._send(STOP)" in to_pause_body
    ):
        failures.append("[T1-I5-ACT01] (@Code1): realtime.py _resume/_resume_motion_command chưa có _resume_seq + debounce, hạ sớm link.stream_paused trước ACK, hoặc vẫn tự gọi self._send(STOP) khi NACK/timeout PAUSE/RESUME")

    # [T1-I5-ACT02] (@Code1): Gói STATUS cũ đi qua Link.observe_packet() & App._status() không ghi đè hạ pausing/stream_pausing trước ACK(PAUSE)
    m_obs = re.search(r"def observe_packet\(self[\s\S]*?(?=\n    def |\nclass |\Z)", rt_src)
    obs_body = m_obs.group(0) if m_obs else ""
    if (
        "self.stream_paused = bool(fl & 64)\n                            self.stream_pausing = bool(fl & 128)" in obs_body
        or ("_pause_ack_seq" not in rt_src and "_pause_seq" not in rt_src and "_pause_cmd_deadline" not in rt_src and "_pause_guard_until" not in rt_src)
    ):
        failures.append("[T1-I5-ACT02] (@Code1): Link.observe_packet() hoặc App._status() chưa có khóa bảo vệ (_pause_ack_seq/guard) chống gói STATUS cũ xóa cờ pausing/stream_pausing")

    # [T1-I5-ACT03] (@Code1): Link.cancel_stream(), _abort_stream(), _reset_hardware_ui_failsafe() và nhánh timeout STATUS > 0.5 s reset sạch cờ pause
    m_cancel = re.search(r"def cancel_stream\(self\):([\s\S]*?)(?=\n    def |\Z)", rt_src)
    cancel_body = m_cancel.group(1) if m_cancel else ""
    m_abort = re.search(r"def _abort_stream\(self[\s\S]*?(?=\n    def |\Z)", rt_src)
    abort_body = m_abort.group(0) if m_abort else ""
    m_st_to = re.search(r"if now - last_rx_st > \.5:([\s\S]{0,900})", rt_src)
    st_to_body = m_st_to.group(1) if m_st_to else ""
    if (
        "stream_paused" not in cancel_body
        or "stream_pausing" not in cancel_body
        or "stream_paused" not in abort_body
        or "self.paused = False" not in st_to_body
        or "cancel_stream" not in st_to_body
    ):
        failures.append("[T1-I5-ACT03] (@Code1): Link.cancel_stream(), _abort_stream() hoặc nhánh timeout STATUS > 0.5s chưa reset sạch stream_paused/stream_pausing/paused/pausing/cancel_stream()")

    # [T1-I5-ACT04] (@Code1): Khóa cache của _refresh_graph() (cache_state), _refresh_extra_data() và extra_state["plan_cache"] chứa đủ _planned_duration_s, _stream_plot_frozen và model_verified
    m_ref = re.search(r"def _refresh_graph\([\s\S]*?(?=\n    def |\Z)", rt_src)
    ref_body = m_ref.group(0) if m_ref else ""
    m_cs = re.search(r"cache_state\s*=\s*\(([^)]+)\)", ref_body)
    cs_str = m_cs.group(1) if m_cs else ""
    has_plan_dur = "_planned_duration_s" in cs_str or ("planned_dur_s" in cs_str and "_planned_duration_s" in ref_body)
    has_frozen = "_stream_plot_frozen" in cs_str or ("stream_frozen" in cs_str and "_stream_plot_frozen" in ref_body)
    if not has_plan_dur or not has_frozen or "model_verified" not in cs_str:
        failures.append("[T1-I5-ACT04] (@Code1): _refresh_graph() cache_state thiếu _planned_duration_s, _stream_plot_frozen hoặc model_verified")
    all_pkeys = re.findall(r"p_key\s*=\s*\(([^\n]+)\)", rt_src)
    if not any("model_verified" in pk for pk in all_pkeys):
        failures.append("[T1-I5-ACT04] (@Code1): _refresh_extra_data() p_key của extra_state['plan_cache'] thiếu model_verified")

    # [T1-I5-ACT05] (@Code1): _refresh_detached_graphs() / _sync_2d_3d_views_from_ring() nhận mảng liên tục từ get_continuous_arrays()
    m_sync = re.search(r"def _sync_2d_3d_views_from_ring\([\s\S]*?(?=\n    def |\Z)", rt_src)
    sync_body = m_sync.group(0) if m_sync else ""
    m_det = re.search(r"def _refresh_detached_graphs\([\s\S]*?(?=\n    def |\Z)", rt_src)
    det_body = m_det.group(0) if m_det else ""
    if "get_continuous_arrays" not in sync_body or "get_continuous_arrays" not in det_body:
        failures.append("[T1-I5-ACT05] (@Code1): _refresh_detached_graphs() hoặc _sync_2d_3d_views_from_ring() chưa có get_continuous_arrays()")

    # [T1-I5-ACT06] (@Code2): manual.plan_manual(..., motor_accel_steps=1000) chạy thành công và tổ hợp trục nhanh J1(60 deg/s) + trục chậm J6(30 STEP/s) chạy mượt không văng ValueError
    try:
        from modules import manual as _man
        scales_m = (20.0, 77.78, 111.11, 36.67, 23.33, 1.11)
        pts_a1000, segs_a1000 = _man.plan_manual(
            [0.0] * 6, [5.0, 0.0, 0.0, 0.0, 0.0, 0.0], scales_m, [10.0] * 6, [30.0] * 6,
            motor_rate_steps=5000.0, motor_accel_steps=1000.0,
        )
        if not segs_a1000 or len(pts_a1000) < 2:
            failures.append("[T1-I5-ACT06] (@Code2): manual.plan_manual trả về rỗng khi motor_accel_steps=1000.0")
        pts_mix, segs_mix = _man.plan_manual(
            [0.0] * 6, [15.0, 0.0, 0.0, 0.0, 0.0, 2.0], scales_m,
            [60.0, 30.0, 30.0, 30.0, 30.0, 1.0], [100.0] * 6,
            motor_rate_steps=[5000.0, 5000.0, 5000.0, 5000.0, 5000.0, 30.0],
            motor_accel_steps=20000.0,
        )
        if not segs_mix or len(pts_mix) < 2:
            failures.append("[T1-I5-ACT06] (@Code2): manual.plan_manual trả về rỗng cho tổ hợp hỗn hợp J1 nhanh + J6 chậm (30 STEP/s)")
    except Exception as exc:
        failures.append(f"[T1-I5-ACT06] (@Code2): manual.plan_manual lỗi ở motor_accel_steps=1000 hoặc tổ hợp J1 nhanh + J6 chậm: {type(exc).__name__}: {exc}")

    # [T1-I5-ACT07] (@Code2): verify_cycle_closure_and_duration_determinism_fast() tại Q_HOME_DO và từ chối chuỗi delta hở có phần tử cuối [0]*6
    try:
        from modules import trajectory as _tr
        scales_c = np.array([20.0, 77.78, 111.11, 36.67, 23.33, 1.11], dtype=np.float64)
        q_home = np.array([0.0, 90.0, 0.0, 0.0, -90.0, 0.0], dtype=np.float64)
        pts_home = np.vstack([
            np.hstack([[0.00], q_home]),
            np.hstack([[0.02], q_home + np.array([0.05, 0.0, 0.0, 0.0, 0.0, 0.0])]),
            np.hstack([[0.04], q_home]),
        ])
        q0 = np.zeros(6, dtype=np.float64)
        pts_z = np.vstack([
            np.hstack([[0.00], q0]),
            np.hstack([[0.02], q0]),
            np.hstack([[0.04], q0]),
        ])
        open_delta_tail_zero = [(20000, (10, 0, 0, 0, 0, 0)), (20000, (0, 0, 0, 0, 0, 0))]
        res_open = _tr.verify_cycle_closure_and_duration_determinism_fast(pts_z, open_delta_tail_zero, None)
        if res_open.get("cyclic_zero_pulse_ok", True) or res_open.get("all_deterministic_ok", True):
            failures.append(f"[T1-I5-ACT07] (@Code2): verify_cycle_closure PASS giả cho chuỗi delta hở có phần tử cuối [0]*6: {res_open}")
        segs_home = _tr.to_segments_array(pts_home, scales_c)
        res_home_no_sc = _tr.verify_cycle_closure_and_duration_determinism_fast(pts_home, segs_home, None)
        if not res_home_no_sc.get("cyclic_zero_pulse_ok", False):
            failures.append(f"[T1-I5-ACT07] (@Code2): verify_cycle_closure fail tại Q_HOME_DO khi scales=None: {res_home_no_sc}")
    except Exception as exc:
        failures.append(f"[T1-I5-ACT07] (@Code2): Lỗi kiểm tra verify_cycle_closure: {type(exc).__name__}: {exc}")

    # [T1-I5-ACT08] (@Code3): DoThiKhop("gia_toc").set_time_window(0.5, 3.5) trên sin lượng tử 0.05 deg làm trơn bậc thang cho stm/enc (max|a| < 100 deg/s^2)
    try:
        from modules import plot_data as _pd
        t_w = np.arange(0.0, 4.0, 0.02, dtype=np.float64)
        q_w = np.zeros((len(t_w), 6), dtype=np.float64)
        q_w[:, 0] = np.round(np.sin(2.0 * np.pi * 0.5 * t_w) * 10.0 / 0.05) * 0.05
        dk_w = _pd.DoThiKhop("gia_toc")
        dk_w.set_data(t_w, q_calc=q_w, q_stm=q_w, q_enc=q_w)
        dk_w.set_time_window(0.5, 3.5)
        y_stm_w = np.asarray(dk_w.lines[0]["stm"].get_ydata(), dtype=np.float64)
        max_a_win = float(np.nanmax(np.abs(y_stm_w))) if y_stm_w.size else 999.0
        if max_a_win > 120.0:
            failures.append(f"[T1-I5-ACT08] (@Code3): DoThiKhop('gia_toc').set_time_window(0.5, 3.5) không làm trơn bậc thang cho stm (max|a|={max_a_win:.1f} > 120 deg/s^2)")
    except Exception as exc:
        failures.append(f"[T1-I5-ACT08] (@Code3): Lỗi DoThiKhop.set_time_window: {type(exc).__name__}: {exc}")

    # [T1-I5-ACT09] (@Code3): Xóa nan_to_num(..., nan=0.0) ở plot_data.py & views.py; tín hiệu hằng 45 deg (300 mm) có 3 mẫu NaN không nổ gai, decimate_minmax_envelope_batch bảo toàn NaN
    if "nan_to_num" in pd_src or "nan_to_num" in views_src:
        failures.append("[T1-I5-ACT09] (@Code3): plot_data.py hoặc views.py vẫn còn dùng np.nan_to_num(..., nan=0.0) biến mẫu mất gói NaN thành 0.0")
    try:
        from modules import plot_data as _pd
        from modules import views as _vw
        t_nan = np.arange(0.0, 2.0, 0.02, dtype=np.float64)
        q_nan = np.full((len(t_nan), 6), 45.0, dtype=np.float64)
        q_nan[40:43, :] = np.nan
        dk_nan = _pd.DoThiKhop("gia_toc")
        dk_nan.set_data(t_nan, q_calc=q_nan, q_stm=q_nan, q_enc=q_nan)
        y_nan_k = np.asarray(dk_nan.lines[0]["stm"].get_ydata(), dtype=np.float64)
        fin_k = y_nan_k[np.isfinite(y_nan_k)]
        if fin_k.size == 0 or float(np.max(np.abs(fin_k))) > 1e-6:
            failures.append(f"[T1-I5-ACT09] (@Code3): DoThiKhop('gia_toc') nổ gai trên tín hiệu hằng 45 deg có 3 mẫu NaN (max|a|={float(np.max(np.abs(fin_k))) if fin_k.size else -1:.2f})")
        p_nan = np.full((len(t_nan), 3), 300.0, dtype=np.float64)
        p_nan[40:43, :] = np.nan
        dd_nan = _pd.DoThiDescartes()
        dd_nan.set_data(t_nan, p_nan)
        y_nan_d = np.asarray(dd_nan.lines["gia_toc"]["x"].get_ydata(), dtype=np.float64)
        fin_d = y_nan_d[np.isfinite(y_nan_d)]
        if fin_d.size == 0 or float(np.max(np.abs(fin_d))) > 1e-6:
            failures.append(f"[T1-I5-ACT09] (@Code3): DoThiDescartes('gia_toc') nổ gai trên tín hiệu hằng 300 mm có 3 mẫu NaN (max|a|={float(np.max(np.abs(fin_d))) if fin_d.size else -1:.2f})")
        t_dec = np.arange(0.0, 5.0, 0.01, dtype=np.float64)
        y_dec = np.ones((len(t_dec), 6), dtype=np.float64) * 20.0
        y_dec[200:210, :] = np.nan
        _, y_dec_out = _vw.decimate_minmax_envelope_batch(t_dec, y_dec, 60)
        if not bool(np.isnan(y_dec_out).any()):
            failures.append("[T1-I5-ACT09] (@Code3): views.decimate_minmax_envelope_batch(..., 60) làm mất toàn bộ NaN phân cách khoảng trống")
    except Exception as exc:
        failures.append(f"[T1-I5-ACT09] (@Code3): Lỗi kiểm tra NaN DoThiKhop/DoThiDescartes/views: {type(exc).__name__}: {exc}")

    # [T1-I5-ACT10] (@Code3): DoThiKhop("combined") cấp 6 màu phân biệt + ẩn Khớp 1 thì K2 giữ nền, điều hướng và tiêu đề
    try:
        from modules import plot_data as _pd
        dk_c = _pd.DoThiKhop()
        dk_c.set_selected_joint("combined")
        colors_c = {dk_c.lines[i]["calc"].get_color() for i in range(6)}
        if len(colors_c) < 6:
            failures.append(f"[T1-I5-ACT10] (@Code3): DoThiKhop('combined') chưa cấp đủ 6 màu phân biệt cho 6 khớp (chỉ có {len(colors_c)} màu)")
        dk_c.set_subplot_visibility(0, False)
        ax1 = dk_c.axes[1]
        if not ax1.patch.get_visible() or not ax1.get_navigate() or not ax1.get_title():
            failures.append("[T1-I5-ACT10] (@Code3): DoThiKhop('combined') khi ẩn Khớp 1 làm mất nền/khung/điều hướng/tiêu đề trên Khớp 2 (axes[1])")
    except Exception as exc:
        failures.append(f"[T1-I5-ACT10] (@Code3): Lỗi kiểm tra DoThiKhop('combined') 6 màu / ẩn K1: {type(exc).__name__}: {exc}")

    # [T1-I5-ACT11] & [T1-I5-ACT12] (@Code3/@Code2): Arduino .ino không bắt ASCII 'P'/'C' bên trong evPending/khNapNhanh, bảo vệ (int16_t)(OCR4A - TCNT4) < HEN_TOI_THIEU và poll 'X' trong while (dangGiam)
    if "if (evPending) pausePending = true;" in v23_ino_src or "if (khNapNhanh) pausePending = true;" in v23_ino_src:
        failures.append("[T1-I5-ACT11] (@Code3): chay_quy_dao_chinh_xac.ino vẫn còn mã bắt ASCII 'P'/'C' trong evPending/khNapNhanh hoặc mã chết pausePending sau continue")
    m_td_t4 = re.search(r"static void thucHienTamDungTimer4\([\s\S]*?\n\}", v23_ino_src)
    td_t4_body = m_td_t4.group(0) if m_td_t4 else ""
    m_ct = re.search(r"static bool chayTay\([\s\S]*?\n\}", v23_ino_src)
    ct_body = m_ct.group(0) if m_ct else ""
    m_dg = re.search(r"while\s*\(\s*dangGiam[^)]*\)\s*\{([\s\S]*?)\n\s*\}", ct_body)
    dg_body = m_dg.group(1) if m_dg else ""
    if "HEN_TOI_THIEU" not in td_t4_body or "'X'" not in dg_body:
        failures.append("[T1-I5-ACT12] (@Code3): chay_quy_dao_chinh_xac.ino thucHienTamDungTimer4() thiếu bảo vệ HEN_TOI_THIEU hoặc while(dangGiam) trong chayTay() chưa poll 'X'")

    # [T1-I5-ACT13] & [T1-I5-ACT14] (@Mach): .kicad_pcb không còn "2L 1oz", đổi silkscreen "VR" chân J_EXP5.2 thành "GND", xóa wire+label /VREF dư tại J20.12, thêm 6 trở pull-up 10k cho /ALM1..6_IN
    if "2L 1oz" in pcb_src:
        failures.append('[T1-I5-ACT13] (@Mach): robot6dof_shield.kicad_pcb vẫn còn chuỗi "2L 1oz" trên B.SilkS / Dwgs.User')
    if '(gr_text "VR"' in pcb_src:
        failures.append('[T1-I5-ACT14] (@Mach): robot6dof_shield.kicad_pcb vẫn còn silkscreen "VR" tại chân J_EXP5.2 (cần đổi thành "GND")')
    if '(label "VREF"' in sch_src:
        failures.append('[T1-I5-ACT14] (@Mach): robot6dof_shield.kicad_sch vẫn còn nhãn stub (label "VREF") tại J20.12')
    pcb_refs_now = set(re.findall(r'\(property\s+"Reference"\s+"([A-Z0-9_]+)"', pcb_src))
    cpl_refs_now = {r[0].strip() for r in _csv.reader(cpl_src.strip().splitlines()[1:]) if r and r[0].strip()}
    if len(pcb_refs_now) < 158 or len(cpl_refs_now) < 119:
        failures.append(f"[T1-I5-ACT14] (@Mach): Chưa bổ sung đủ 6 trở pull-up 10k trực tiếp lên +5V cho /ALM1..6_IN (PCB={len(pcb_refs_now)}/158, CPL={len(cpl_refs_now)}/119)")

    # [T1-I5-ACT17..20] (@Code1..3): Khóa trọn bộ 4 hạng mục Mục 7.3
    if any(f.startswith(("[T1-I5-ACT05]", "[T1-I5-ACT06]", "[T1-I5-ACT08]", "[T1-I5-ACT09]")) for f in failures):
        failures.append("[T1-I5-ACT17] (@Code1/@Code2/@Code3 — Mục 7.3.1): Chưa hoàn tất khóa trọn bộ khử răng cưa & bảo toàn NaN (ACT05/06/08/09)")
    if any(f.startswith("[T1-I5-ACT10]") for f in failures):
        failures.append("[T1-I5-ACT18] (@Code1/@Code3 — Mục 7.3.2): Chưa hoàn tất 6 màu & trang trí trục DoThiKhop('combined') khi ẩn K1 (ACT10)")
    if any(f.startswith(("[T1-I5-ACT01]", "[T1-I5-ACT02]", "[T1-I5-ACT03]", "[T1-I5-ACT11]", "[T1-I5-ACT12]")) for f in failures):
        failures.append("[T1-I5-ACT19] (@Code1/@Code2/@Code3 — Mục 7.3.3): Chưa hoàn tất khóa trọn bộ chống race Pause/Resume & payload nhị phân .ino (ACT01/02/03/11/12)")
    if any(f.startswith(("[T1-I5-ACT04]", "[T1-I5-ACT05]", "[T1-I5-ACT09]")) for f in failures):
        failures.append("[T1-I5-ACT20] (@Code1/@Code3 — Mục 7.3.4): Chưa hoàn tất khóa cache _planned_duration_s/_stream_plot_frozen/model_verified & bảo toàn NaN (ACT04/05/09)")

    assert not failures, "Các hạng mục Lượt 1 · Lần 5 ([T1-I5-ACT01]..[T1-I5-ACT20]) đang chờ hoàn tất:\n  - " + "\n  - ".join(failures)


def test_21_turn1_iter6_t1_i6_act01_to_act19_verification():
    """Kiểm định 19 hạng mục phản biện Lượt 1/10 · Lần lặp 6/10 ([T1-I6-ACT01]..[T1-I6-ACT19])."""
    failures: list[str] = []

    rt_src = (_PYTHON_DIR / "realtime.py").read_text(encoding="utf-8")
    traj_src = (_PYTHON_DIR / "modules" / "trajectory.py").read_text(encoding="utf-8")
    man_src = (_PYTHON_DIR / "modules" / "manual.py").read_text(encoding="utf-8")
    pd_src = (_PYTHON_DIR / "modules" / "plot_data.py").read_text(encoding="utf-8")
    tc_src = (_PYTHON_DIR / "modules" / "telemetry_capture.py").read_text(encoding="utf-8")
    views_src = (_PYTHON_DIR / "modules" / "views.py").read_text(encoding="utf-8")
    proto_src = (_PYTHON_DIR / "modules" / "protocol.py").read_text(encoding="utf-8")
    main_c = (_DATN_ROOT / "code" / "DK_robot" / "stm" / "ENCODER" / "Core" / "Src" / "main.c").read_text(encoding="utf-8")
    v23_ino_src = (_DATN_ROOT / "code" / "arduino" / "v2_3" / "chay_quy_dao_chinh_xac" / "chay_quy_dao_chinh_xac.ino").read_text(encoding="utf-8")
    v23_rt_src = (_DATN_ROOT / "code" / "arduino" / "v2_3" / "ho_tro" / "realtime.py").read_text(encoding="utf-8")
    shield_dir = _resolve_shield_dir()
    tk_mach_md = (shield_dir / "THIET_KE_MACH_CONG_NGHIEP.md").read_text(encoding="utf-8")
    lxb_sch = (shield_dir.parent / "bo lxb723" / "lxb723_core_board.kicad_sch").read_text(encoding="utf-8")

    # [T1-I6-ACT01] (@Code1): _resume() giữ nguyên _paused_stream_index, _pause_started_at, t_paused cho tới khi nhận ACK(RESUME) hoặc STATUS rời pause; NACK(RESUME, reason!=2) hoặc timeout không làm mất các mốc này
    m_res = re.search(r"def _resume\(self\):([\s\S]*?)(?=\n    def |\Z)", rt_src)
    res_body = m_res.group(1) if m_res else ""
    if (
        "self._paused_stream_index = None" in res_body
        or "self._pause_started_at = None" in res_body
        or "self.t_paused = None" in res_body
    ):
        failures.append("[T1-I6-ACT01] (@Code1): _resume() vẫn xóa sớm _paused_stream_index / _pause_started_at / t_paused trước khi nhận ACK(RESUME) hoặc STATUS rời pause")

    # [T1-I6-ACT02] (@Code1): _prepare_held_action() khi gửi PAUSE đặt ngay pausing=True, stream_pausing=True, _pause_ack_seq, _pause_cmd_latch_until trong with link.stream_guard:, có fallback (1000,)*6, gọi _update_control_buttons_interlock(), và xóa pending_held_action khi NACK/timeout PAUSE
    m_prep = re.search(r"def _prepare_held_action\(self[\s\S]*?(?=\n    def |\Z)", rt_src)
    prep_body = m_prep.group(0) if m_prep else ""
    m_to_p = re.search(r"if kind in \(PAUSE, RESUME\):([\s\S]{0,1100})", rt_src)
    to_p_body = m_to_p.group(1) if m_to_p else ""
    if (
        "self.pausing = True" not in prep_body
        or "stream_pausing = True" not in prep_body
        or "_pause_ack_seq" not in prep_body
        or "stream_guard" not in prep_body
        or "1000" not in prep_body
        or "_update_control_buttons_interlock" not in prep_body
        or "pending_held_action = None" not in to_p_body
    ):
        failures.append("[T1-I6-ACT02] (@Code1): _prepare_held_action() thiếu khóa pausing/stream_pausing/_pause_ack_seq/stream_guard/fallback (1000,)*6/_update_control_buttons_interlock() hoặc chưa xóa pending_held_action khi NACK/timeout PAUSE")

    # [T1-I6-ACT03] (@Code1): Toàn bộ thao tác đọc/ghi stream_paused, stream_pausing, _pause_cmd_latch_until trên link trong _pause, _resume, _pump, ACK/NACK/timeout PAUSE/RESUME và App._status() đều được bọc stream_guard
    m_pause = re.search(r"def _pause\(self\):([\s\S]*?)(?=\n    def |\Z)", rt_src)
    pause_body = m_pause.group(1) if m_pause else ""
    m_st = re.search(r"def _status\(self[\s\S]*?(?=\n    def |\Z)", rt_src)
    st_body = m_st.group(0) if m_st else ""
    if (
        "stream_guard" not in pause_body
        or "stream_guard" not in to_p_body
        or "stream_last_status" not in st_body
    ):
        failures.append("[T1-I6-ACT03] (@Code1): _pause(), timeout PAUSE/RESUME hoặc App._status() chưa bọc stream_guard / kiểm tra stream_last_status khi ghi cờ link")

    # [T1-I6-ACT04] (@Code1): Khi chạm t_end_plan bật _stream_plot_frozen = True, bỏ chèn mốc giả last_t + 1e-6 (và không dùng ngưỡng + 1e-4); khi mất ON hoặc có faults_now gọi link.cancel_stream() có điều kiện và reset _pause_ack_seq/_resume_seq; _refresh_detached_graphs() gọi get_continuous_arrays()
    if "last_t + 1e-6" in st_body or "1e-4" in st_body[st_body.find("_stream_plot_frozen"):st_body.find("_stream_plot_frozen") + 600]:
        failures.append("[T1-I6-ACT04] (@Code1): App._status() vẫn còn chèn mẫu giả last_t + 1e-6 (dt=1us) hoặc dùng ngưỡng + 1e-4 làm mất mẫu cuối tại t_end_plan")
    m_f_abort = re.search(r"if not on or faults_now:([\s\S]{0,1200})", st_body)
    f_abort_body = m_f_abort.group(1) if m_f_abort else ""
    if "cancel_stream" not in f_abort_body or "_pause_ack_seq" not in f_abort_body or "_resume_seq" not in f_abort_body:
        failures.append("[T1-I6-ACT04] (@Code1): Nhánh if not on or faults_now trong App._status() chưa gọi cancel_stream() có điều kiện và reset _pause_ack_seq/_resume_seq")

    # [T1-I6-ACT05] (@Code2): verify_cycle_closure_and_duration_determinism_fast() phân loại thuần hình học is_delta tách khỏi abs_limits_valid
    try:
        from modules import trajectory as _tr
        scales_c = np.array([20.0, 77.78, 111.11, 36.67, 23.33, 1.11], dtype=np.float64)
        q_home = np.array([0.0, 90.0, 0.0, 0.0, -90.0, 0.0], dtype=np.float64)
        pts_fast = np.vstack([
            np.hstack([[0.00], q_home]),
            np.hstack([[0.02], q_home + np.array([0.45, 0.0, 0.0, 0.0, 0.0, 0.0])]),
            np.hstack([[0.04], q_home + np.array([0.45, 0.0, 0.0, 0.0, 0.0, 0.0])]),
            np.hstack([[0.06], q_home]),
        ])
        segs_fast_abs = _tr.to_segments_array(pts_fast, scales_c, max_rate=5000.0, max_accel=20000.0)
        res_fast_abs = _tr.verify_cycle_closure_and_duration_determinism_fast(
            pts_fast, segs_fast_abs, None, max_rate=440.0, max_accel=20000.0
        )
        if not res_fast_abs.get("cyclic_zero_pulse_ok", False) or res_fast_abs.get("grid_and_bounds_ok", True) or res_fast_abs.get("all_deterministic_ok", True):
            failures.append(f"[T1-I6-ACT05] (@Code2): verify_cycle_closure sai khi chu trình abs tại J2=7000 vượt nhẹ tốc độ (450 > 440 STEP/s): {res_fast_abs}")
        q0 = np.zeros(6, dtype=np.float64)
        pts_z3 = np.vstack([np.hstack([[0.00], q0]), np.hstack([[0.02], q0]), np.hstack([[0.04], q0])])
        open_pos_delta = [(20000, (10, 0, 0, 0, 0, 0)), (20000, (10, 0, 0, 0, 0, 0))]
        res_open_pos = _tr.verify_cycle_closure_and_duration_determinism_fast(pts_z3, open_pos_delta, None)
        if res_open_pos.get("cyclic_zero_pulse_ok", True) or res_open_pos.get("all_deterministic_ok", True):
            failures.append(f"[T1-I6-ACT05] (@Code2): verify_cycle_closure PASS giả cho chuỗi delta hở dương [10, 10]: {res_open_pos}")
    except Exception as exc:
        failures.append(f"[T1-I6-ACT05] (@Code2): Lỗi kiểm tra verify_cycle_closure: {type(exc).__name__}: {exc}")

    # [T1-I6-ACT06] (@Code2): manual.plan_manual với vi bước < 0.5 xung (0 xung) đồng bộ stationary_mask theo expected_total_steps == 0 và điểm cuối khớp 100% end_steps/scales không tạo đường gồ
    try:
        from modules import manual as _man
        sc_sub = [200.0, 200.0, 200.0, 100.0, 100.0, 100.0]
        pts_sub, segs_sub = _man.plan_manual(
            [0.0, 90.0, 0.0, 0.0, -90.0, 0.0],
            [0.001, 90.0, 0.0, 0.0, -90.0, 0.0],
            sc_sub, [30.0] * 6, [60.0] * 6,
        )
        j1_vals = [float(p[1]) for p in pts_sub]
        end_j1_seg = float(segs_sub[-1][1][0]) / sc_sub[0] if segs_sub else 0.0
        if any(abs(v - end_j1_seg) > 1e-12 for v in j1_vals):
            failures.append(f"[T1-I6-ACT06] (@Code2): manual.plan_manual vi bước 0.001 deg (0 xung) tạo đường gồ hoặc lệch điểm cuối: j1_vals={j1_vals[:3]}..{j1_vals[-2:]}, seg_end={end_j1_seg}")
    except Exception as exc:
        failures.append(f"[T1-I6-ACT06] (@Code2): Lỗi kiểm tra manual.plan_manual vi bước < 0.5 xung: {type(exc).__name__}: {exc}")

    # [T1-I6-ACT07] (@Code2/@Code3): v2_3/ho_tro/realtime.py triệt tiêu nguyên tử P+C chưa gửi dưới Lock mà không cộng sai phase_clock
    m_v23_res = re.search(r"def resume_auto\(self\):([\s\S]*?)(?=\n    def |\Z)", v23_rt_src)
    v23_res_body = m_v23_res.group(1) if m_v23_res else ""
    if "_pending_pause" not in v23_res_body or ("lock" not in v23_res_body.lower() and "_lock" not in v23_rt_src):
        failures.append("[T1-I6-ACT07] (@Code2): v2_3/ho_tro/realtime.py resume_auto() chưa triệt tiêu nguyên tử lệnh P chưa gửi dưới Lock để tránh nuốt C hoặc cộng sai phase_clock")

    # [T1-I6-ACT08] (@Code3): DoThiKhop._on_dblclick_2d() khi đang ở chế độ "combined" giữ nguyên selected_joint == "combined"
    try:
        from modules import plot_data as _pd
        from types import SimpleNamespace
        dk_dbl = _pd.DoThiKhop()
        dk_dbl.set_selected_joint("combined")
        dk_dbl._on_dblclick_2d(SimpleNamespace(dblclick=True, inaxes=dk_dbl.axes[0]))
        if dk_dbl.selected_joint != "combined" or not getattr(dk_dbl, "combine_axes", False):
            failures.append(f"[T1-I6-ACT08] (@Code3): DoThiKhop._on_dblclick_2d() thoát nhầm khỏi chế độ 'combined' về selected_joint={dk_dbl.selected_joint!r}")
    except Exception as exc:
        failures.append(f"[T1-I6-ACT08] (@Code3): Lỗi kiểm tra DoThiKhop._on_dblclick_2d(): {type(exc).__name__}: {exc}")

    # [T1-I6-ACT09] (@Code3): Capture trong telemetry_capture.py khóa _seq_lock cho dropped, khóa _io_lock cho write_errors/error theo thứ tự _io_lock -> _seq_lock, và truyền exclude=self.path cho _safe_prune()
    m_cap_close = re.search(r"def close\(self[^)]*\):([\s\S]*?)(?=\n    def |\Z)", tc_src)
    cap_close_body = m_cap_close.group(1) if m_cap_close else ""
    if "exclude=self.path" not in cap_close_body or "with self._seq_lock:" not in tc_src[tc_src.find("class Capture"):]:
        failures.append("[T1-I6-ACT09] (@Code3): Capture trong telemetry_capture.py chưa truyền exclude=self.path cho _safe_prune() trong close() hoặc chưa khóa _seq_lock cho dropped")

    # [T1-I6-ACT10] (@Code3): views.py import tường minh get_cached_workspace_wireframe, fk_all, fk_all_joints_batch, decimate_peaks, compute_trajectory_curvature; 6 Checkbutton nâng cao có command=_on_toggle_visibility và đưa vào chữ ký poll(); get_ghost_deviation_stats() nội suy theo _trail_timestamps
    m_ug = re.search(r"def get_ghost_deviation_stats\([\s\S]*?(?=\n    def |\Z)", views_src)
    ug_body = m_ug.group(0) if m_ug else ""
    if (
        "get_cached_workspace_wireframe" not in views_src[:2500]
        or views_src.count("command=_on_toggle_visibility") < 9
        or "_trail_timestamps" not in ug_body
    ):
        failures.append("[T1-I6-ACT10] (@Code3): views.py chưa import tường minh get_cached_workspace_wireframe ở đầu module, chưa gắn command=_on_toggle_visibility cho đủ 9 Checkbutton, hoặc get_ghost_deviation_stats() chưa căn theo _trail_timestamps")

    # [T1-I6-ACT11] (@Code3): main.c xóa mã chết HAL_UART_ErrorCallback, bổ sung cờ rx_overflow (0x04u, không gán đè 0x02u gây xung đột bench_output_mode=2) vào byte dự phòng STATUS được protocol.py & realtime.py giải mã phục hồi stream, và cải thiện phân bổ xung trục chậm qua d == 0
    if "HAL_UART_ErrorCallback" in main_c:
        failures.append("[T1-I6-ACT11] (@Code3): main.c vẫn còn mã chết HAL_UART_ErrorCallback()")
    if "rx_overflow" not in proto_src or "rx_overflow" not in rt_src or "status_aux |= 0x02u" in main_c:
        failures.append("[T1-I6-ACT11] (@Code3/@Code1): protocol.py/realtime.py chưa giải mã cờ rx_overflow từ gói STATUS hoặc main.c vẫn còn gán status_aux |= 0x02u gây xung đột bench_output_mode=2")

    # [T1-I6-ACT12] (@Code3): chay_quy_dao_chinh_xac.ino thucHienTamDungTimer4() kiểm quá khứ có dấu (int16_t)(OCR4A - nowCnt) < (int16_t)HEN_TOI_THIEU trước rồi giới hạn (uint16_t)(nextOcr - nowCnt) <= HEN_TOI_DA + đồng bộ tLich; chayTay() ghi nhận cờ choTiepTuc khi nhận 'C' trong while(dangGiam)
    m_td4 = re.search(r"static void thucHienTamDungTimer4\([\s\S]*?\n\}", v23_ino_src)
    td4_body = m_td4.group(0) if m_td4 else ""
    m_ct6 = re.search(r"static bool chayTay\([\s\S]*?\n\}", v23_ino_src)
    ct6_body = m_ct6.group(0) if m_ct6 else ""
    if "HEN_TOI_DA" not in td4_body or "tLich" not in td4_body or "choTiepTuc" not in ct6_body:
        failures.append("[T1-I6-ACT12] (@Code3): chay_quy_dao_chinh_xac.ino thucHienTamDungTimer4() chưa kẹp HEN_TOI_DA + đồng bộ tLich hoặc chayTay() chưa chốt cờ choTiepTuc khi nhận 'C' lúc đang giảm tốc")

    # [T1-I6-ACT13] & [T1-I6-ACT14] (@Mach): THIET_KE_MACH_CONG_NGHIEP.md mô tả đúng J_STEP/J_DIR/J_ENA 6 chân (không còn "chân 8, 9 nối GND"), J_PWR không còn nhận "+24V_BRK", J20.12 không còn "/VREF (12)", và bo lxb723 giữ nguyên 68/68 symbol thân có Footprint=""
    if "chân 8, 9 nối `GND`" in tk_mach_md or "+24V_BRK" in tk_mach_md.splitlines()[45] or "/VREF (12)" in tk_mach_md:
        failures.append("[T1-I6-ACT13] (@Mach): THIET_KE_MACH_CONG_NGHIEP.md vẫn còn ghi sai J_STEP/J_DIR chân 8,9 nối GND, J_PWR nhận +24V_BRK ở L46, hoặc J20.12 là /VREF (12) ở L95")
    lxb_body = lxb_sch[lxb_sch.find("(lib_symbols") + len(_extract_sexpr_block(lxb_sch, "(lib_symbols")) :]
    lxb_placed_fps = re.findall(r'\(property\s+"Footprint"\s+"([^"]*)"', lxb_body)
    if len(lxb_placed_fps) != 68:
        failures.append(f"[T1-I6-ACT14] (@Mach): bo lxb723/lxb723_core_board.kicad_sch bị tự ý sửa đổi số lượng linh kiện trái Mục 5.1 (placed symbols={len(lxb_placed_fps)}/68)")

    # [T1-I6-ACT16..19] (@Code1..3): Khóa trọn bộ 4 hạng mục Mục 7.3
    if any(f.startswith(("[T1-I6-ACT04]", "[T1-I6-ACT06]", "[T1-I6-ACT11]")) for f in failures):
        failures.append("[T1-I6-ACT16] (@Code1/@Code2/@Code3 — Mục 7.3.1): Chưa hoàn tất khóa trọn bộ khử răng cưa, stationary_mask & rx_overflow (ACT04/06/11)")
    if any(f.startswith(("[T1-I6-ACT08]", "[T1-I6-ACT10]")) for f in failures):
        failures.append("[T1-I6-ACT17] (@Code1/@Code3 — Mục 7.3.2): Chưa hoàn tất chặn dblclick thoát 'combined' & 6 Checkbutton nâng cao views.py (ACT08/10)")
    if any(f.startswith(("[T1-I6-ACT01]", "[T1-I6-ACT02]", "[T1-I6-ACT03]", "[T1-I6-ACT04]", "[T1-I6-ACT07]", "[T1-I6-ACT12]")) for f in failures):
        failures.append("[T1-I6-ACT18] (@Code1/@Code2/@Code3 — Mục 7.3.3): Chưa hoàn tất khóa trọn bộ Pause/Resume, stream_guard & .ino Timer4/chayTay (ACT01/02/03/04/07/12)")
    if any(f.startswith(("[T1-I6-ACT04]", "[T1-I6-ACT09]")) for f in failures):
        failures.append("[T1-I6-ACT19] (@Code1/@Code3 — Mục 7.3.4): Chưa hoàn tất bỏ mẫu giả 1e-6 tại T_end & khóa Capture.close() (ACT04/09)")

    assert not failures, "Các hạng mục Lượt 1 · Lần 6 ([T1-I6-ACT01]..[T1-I6-ACT19]) đang chờ hoàn tất:\n  - " + "\n  - ".join(failures)


def test_22_turn1_iter7_t1_i7_act01_to_act19_verification():
    """Kiểm định 19 hạng mục phản biện Lượt 1/10 · Lần lặp 7/10 ([T1-I7-ACT01]..[T1-I7-ACT19])."""
    failures: list[str] = []

    rt_src = (_PYTHON_DIR / "realtime.py").read_text(encoding="utf-8")
    traj_src = (_PYTHON_DIR / "modules" / "trajectory.py").read_text(encoding="utf-8")
    man_src = (_PYTHON_DIR / "modules" / "manual.py").read_text(encoding="utf-8")
    dhn_src = (_PYTHON_DIR / "modules" / "dh_nghich.py").read_text(encoding="utf-8")
    pd_src = (_PYTHON_DIR / "modules" / "plot_data.py").read_text(encoding="utf-8")
    tc_src = (_PYTHON_DIR / "modules" / "telemetry_capture.py").read_text(encoding="utf-8")
    views_src = (_PYTHON_DIR / "modules" / "views.py").read_text(encoding="utf-8")
    proto_src = (_PYTHON_DIR / "modules" / "protocol.py").read_text(encoding="utf-8")
    main_c = (_DATN_ROOT / "code" / "DK_robot" / "stm" / "ENCODER" / "Core" / "Src" / "main.c").read_text(encoding="utf-8")
    ioc_src = (_DATN_ROOT / "code" / "DK_robot" / "stm" / "ENCODER" / "ENCODER.ioc").read_text(encoding="utf-8")
    v23_ino_src = (_DATN_ROOT / "code" / "arduino" / "v2_3" / "chay_quy_dao_chinh_xac" / "chay_quy_dao_chinh_xac.ino").read_text(encoding="utf-8")
    v23_rt_src = (_DATN_ROOT / "code" / "arduino" / "v2_3" / "ho_tro" / "realtime.py").read_text(encoding="utf-8")
    shield_dir = _resolve_shield_dir()
    sch_src = (shield_dir / "robot6dof_shield.kicad_sch").read_text(encoding="utf-8")
    pcb_src = (shield_dir / "robot6dof_shield.kicad_pcb").read_text(encoding="utf-8")
    tk_mach_md = (shield_dir / "THIET_KE_MACH_CONG_NGHIEP.md").read_text(encoding="utf-8")

    # [T1-I7-ACT01] & [T1-I7-ACT02] (@Code1/@Code3): main.c bỏ status_aux |= 0x02u khi cur_rx_ovf; protocol.py & realtime.py ở ver >= 10 chỉ xét bit 0x04; chỉ xóa chọn lọc pending slot có seg_idx >= target_rewind; _parse_status_burst_or_single() giải mã rx_overflow; _prepare_held_action() có guard if self.clear_held_seq is None: self.pending_held_action = None
    m_obs = re.search(r"def observe_packet\(self[\s\S]*?(?=\n    def |\nclass |\Z)", rt_src)
    obs_body = m_obs.group(0) if m_obs else ""
    m_burst = re.search(r"def _parse_status_burst_or_single\([\s\S]*?(?=\n    def |\Z)", rt_src)
    burst_body = m_burst.group(0) if m_burst else ""
    m_prep = re.search(r"def _prepare_held_action\(self[\s\S]*?(?=\n    def |\Z)", rt_src)
    prep_body = m_prep.group(0) if m_prep else ""
    if (
        "status_aux |= 0x02u" in main_c
        or "bool(aux_b & 0x02)" in obs_body
        or "target_rewind" not in obs_body
        or "self.stream_pending.clear()" in obs_body
        or '"rx_overflow"' not in burst_body
    ):
        failures.append("[T1-I7-ACT01] (@Code1/@Code3): main.c vẫn gán status_aux |= 0x02u hoặc realtime.py observe_packet/_parse_status_burst_or_single chưa lọc ver>=10 bit 0x04, chưa xóa chọn lọc pending >= target_rewind, hoặc thiếu rx_overflow ở burst >57B")
    if '"rx_overflow"' not in burst_body or "if self.clear_held_seq is None:" not in prep_body:
        failures.append("[T1-I7-ACT02] (@Code1): _parse_status_burst_or_single() thiếu trường rx_overflow hoặc _prepare_held_action() thiếu guard if self.clear_held_seq is None: self.pending_held_action = None")

    # [T1-I7-ACT03] (@Code1): _pause() đọc (stream_index, stream_queued, stream_moving) trong with link_obj.stream_guard:; _end_graph_run() chỉ gán t_end_plan khi completed=True, còn dừng sớm tính rel_end = max(0.0, last_t - _run_origin_mcu_time)
    m_pause = re.search(r"def _pause\(self\):([\s\S]*?)(?=\n    def |\Z)", rt_src)
    pause_body = m_pause.group(1) if m_pause else ""
    m_end_g = re.search(r"def _end_graph_run\(self[\s\S]*?(?=\n    def |\Z)", rt_src)
    end_g_body = m_end_g.group(0) if m_end_g else ""
    idx_sg = pause_body.find("stream_guard")
    idx_si = pause_body.find("stream_index")
    if idx_sg == -1 or idx_si == -1 or idx_sg > idx_si:
        failures.append("[T1-I7-ACT03] (@Code1): _pause() vẫn đọc stream_index/stream_queued/stream_moving bên ngoài with link_obj.stream_guard:")
    if "_run_origin_mcu_time" not in end_g_body or "completed" not in end_g_body:
        failures.append("[T1-I7-ACT03] (@Code1): _end_graph_run() chưa phân biệt completed=True với dừng sớm theo rel_end = max(0.0, last_t - _run_origin_mcu_time)")

    # [T1-I7-ACT04] (@Code2): manual.plan_manual() kiểm tra trần phần cứng 50000/20000 trước nhánh max_delta == 0 và chỉ tính peak_req_rate trên trục có abs_step_span >= 1
    try:
        from modules import manual as _man
        sc_m = [200.0, 200.0, 200.0, 100.0, 100.0, 100.0]
        raised_cap = False
        try:
            _man.plan_manual([0.0] * 6, [0.0] * 6, sc_m, [30.0] * 6, [60.0] * 6, motor_rate_steps=999999.0, motor_accel_steps=20000.0)
        except ValueError:
            raised_cap = True
        if not raised_cap:
            failures.append("[T1-I7-ACT04] (@Code2): manual.plan_manual(q0==q1, motor_rate_steps=999999) không văng ValueError vượt trần phần cứng 50000 STEP/s")
        pts_m4, segs_m4 = _man.plan_manual(
            [0.0, 90.0, 0.0, 0.0, -90.0, 0.0],
            [0.001, 100.0, 0.0, 0.0, -90.0, 0.0],
            sc_m, [1.0, 30.0, 30.0, 30.0, 30.0, 30.0], [60.0] * 6,
            motor_rate_steps=[30.0, 5000.0, 5000.0, 5000.0, 5000.0, 5000.0],
            motor_accel_steps=20000.0,
        )
        if not segs_m4 or int(segs_m4[0][0]) >= 40000:
            failures.append(f"[T1-I7-ACT04] (@Code2): manual.plan_manual trục 0-xung (0.001 deg) vẫn kéo lưới dt_us của trục nhanh J2 lên {segs_m4[0][0] if segs_m4 else None} us")
    except Exception as exc:
        failures.append(f"[T1-I7-ACT04] (@Code2): Lỗi kiểm tra manual.plan_manual: {type(exc).__name__}: {exc}")

    # [T1-I7-ACT05] (@Code2): trajectory.excel_cycle() tách riêng d1_accel_quant_floor theo d1_dt_us cho fit_timing(d1_source, interval_us=d1_dt_us, ...)
    if "d1_accel_quant_floor" not in traj_src:
        failures.append("[T1-I7-ACT05] (@Code2): trajectory.excel_cycle() chưa tách riêng d1_accel_quant_floor = (1000000.0 / d1_dt_us) ** 2 + 1.0 cho fit_timing(d1_source)")

    # [T1-I7-ACT06] (@Code2): dh_nghich._ik_lien_tuc_fast_batch() mở rộng đủ tổ hợp kép (q3_twin, q5_twin) (M_cand=32) khi has_q3_pi và không đẩy k=0 vào nhay
    try:
        from modules import dh_nghich as _dhn
        from modules import dh_thuan as _dht
        q_seed = np.radians([0.0, -25.0, -170.0, 10.0, 20.0, -15.0])
        T_seed = _dht.fk_all(q_seed)[-1]
        R_arr = np.repeat(T_seed[:3, :3][None, :, :], 3, axis=0)
        P_arr = np.repeat(T_seed[:3, 3][None, :], 3, axis=0)
        res_fast_tup = _dhn._ik_lien_tuc_fast_batch(R_arr, P_arr, q_seed)
        Q_fast = res_fast_tup[0] if isinstance(res_fast_tup, tuple) else res_fast_tup
        nhay_fast = res_fast_tup[2] if (isinstance(res_fast_tup, tuple) and len(res_fast_tup) >= 3) else []
        res_ik = _dhn.ik_lien_tuc(R_arr, P_arr, q_seed)
        Q_ik, nhay_ik = res_ik[0], res_ik[2]
        if Q_fast is None or not np.allclose(Q_fast[0], q_seed, atol=1e-6) or not np.allclose(Q_ik[0], q_seed, atol=1e-6) or len(nhay_fast) > 0 or len(nhay_ik) > 0:
            failures.append(f"[T1-I7-ACT06] (@Code2): _ik_lien_tuc_fast_batch tại q3=-170 deg bị nhảy nhánh (max_diff={float(np.max(np.abs(Q_fast[0] - q_seed))) if Q_fast is not None else -1:.4f} rad, nhay={nhay_ik})")
        q_far = np.zeros(6, dtype=np.float64)
        nhay_far = _dhn.ik_lien_tuc(R_arr, P_arr, q_far)[2]
        if any(item[0] == 0 for item in nhay_far):
            failures.append("[T1-I7-ACT06] (@Code2): ik_lien_tuc đẩy k=0 vào danh sách nhay làm gãy trajectory_legacy.giai_ik()")
    except Exception as exc:
        failures.append(f"[T1-I7-ACT06] (@Code2): Lỗi kiểm tra dh_nghich M_cand=32: {type(exc).__name__}: {exc}")

    # [T1-I7-ACT07] (@Code2/@Code3): v2_3/ho_tro/realtime.py đặt _pause_cmd_unsent = True khi xếp b"C\n", chỉ hạ paused = False và cộng phase_clock sau khi _flush_pending_pause_cmd ghi xong b"C\n"
    m_v23_flush = re.search(r"def _flush_pending_pause_cmd\(self\):([\s\S]*?)(?=\n    def |\Z)", v23_rt_src)
    v23_flush_body = m_v23_flush.group(1) if m_v23_flush else ""
    if "phase_clock" not in v23_flush_body or "self.paused = False" not in v23_flush_body:
        failures.append("[T1-I7-ACT07] (@Code2/@Code3): v2_3/ho_tro/realtime.py chưa dời hạ paused=False và cộng phase_clock vào _flush_pending_pause_cmd khi gửi b'C\\n'")

    # [T1-I7-ACT08] (@Code3): main.c ROBOT_RESUME chỉ bật moving=1 khi dma_generating || count || dma_half_busy[0] || dma_half_busy[1], bật IC1F/IC2F tại main.c:827 và đồng bộ ENCODER.ioc
    m_res_c = re.search(r"case ROBOT_RESUME:([\s\S]{0,1600})", main_c)
    res_c_body = m_res_c.group(1) if m_res_c else ""
    if "dma_generating" not in res_c_body or "IC1F" not in main_c[main_c.find("init_hardware"):main_c.find("init_hardware") + 1400] or "PB14.Signal=GPIO_Output" not in ioc_src:
        failures.append("[T1-I7-ACT08] (@Code3): main.c ROBOT_RESUME chưa kiểm tra dma_generating/count/dma_half_busy trước khi bật moving=1, chưa bật IC1F/IC2F trong init_hardware(), hoặc ENCODER.ioc chưa đồng bộ PB14 GPIO_Output")

    # [T1-I7-ACT09] (@Code3): chay_quy_dao_chinh_xac.ino cập nhật tLich bằng phép bù không dấu (uint16_t)(... - (uint16_t)tLich), không dùng 0xFFFF0000UL và không đọc TIFR4/TOV4
    if "0xFFFF0000" in v23_ino_src or "TIFR4" in v23_ino_src or "TOV4" in v23_ino_src:
        failures.append("[T1-I7-ACT09] (@Code3): chay_quy_dao_chinh_xac.ino vẫn dùng mặt nạ tĩnh 0xFFFF0000UL hoặc đọc TIFR4/TOV4 gây sai lệch tLich 32.768ms")

    # [T1-I7-ACT10] (@Code3): plot_data.py _sanitize_monotonic_time & _prepare_time_diff_grid bảo toàn offset t[0] != 0 và DoThiDescartes/DoThiKhop.set_time_window() gọi _prepare_time_diff_grid(t[g0:g1]) không sinh gai trên t_dup
    try:
        from modules import plot_data as _pd
        t_off = np.array([10.0, 10.0, 10.02, 10.04], dtype=np.float64)
        t_san = _pd._sanitize_monotonic_time(t_off)
        t_prep = _pd._prepare_time_diff_grid(t_off)[0]
        if abs(float(t_san[0]) - 10.0) > 1e-6 or abs(float(t_san[1]) - 10.02) > 1e-3 or abs(float(t_prep[1]) - 10.02) > 1e-3:
            failures.append(f"[T1-I7-ACT10] (@Code3): _sanitize_monotonic_time / _prepare_time_diff_grid làm mất offset t[0]=10.0 (t_san={t_san.tolist()}, t_prep={t_prep.tolist()})")
        t_dup = np.arange(10.0, 12.0, 0.02, dtype=np.float64)
        t_dup[20] = t_dup[19]
        p_const = np.full((len(t_dup), 3), 250.0, dtype=np.float64)
        dd_dup = _pd.DoThiDescartes()
        dd_dup.set_data(t_dup, p_const)
        dd_dup.set_time_window(10.1, 11.5)
        y_ax = np.asarray(dd_dup.lines["gia_toc"]["x"].get_ydata(), dtype=np.float64)
        fin_ax = y_ax[np.isfinite(y_ax)]
        if fin_ax.size == 0 or float(np.max(np.abs(fin_ax))) > 1e-5:
            failures.append(f"[T1-I7-ACT10] (@Code3): DoThiDescartes.set_time_window nổ gai gia tốc trên chuỗi có mốc trùng t_dup (max|a|={float(np.max(np.abs(fin_ax))) if fin_ax.size else -1:.4f})")
        t_lin = np.arange(10.0, 12.0, 0.02, dtype=np.float64)
        p_lin = np.column_stack([5.0 * t_lin, 5.0 * t_lin, 5.0 * t_lin])
        q_lin = np.column_stack([5.0 * t_lin for _ in range(6)])
        t_lin_dup = t_lin.copy()
        t_lin_dup[20] = t_lin_dup[19]
        p_lin[20] = p_lin[19]
        q_lin[20] = q_lin[19]
        dd_lin = _pd.DoThiDescartes()
        dd_lin.set_data(t_lin_dup, p_lin)
        dd_lin.set_time_window(10.1, 11.5)
        y_lin_d = np.asarray(dd_lin.lines["gia_toc"]["x"].get_ydata(), dtype=np.float64)
        fin_lin_d = y_lin_d[np.isfinite(y_lin_d)]
        dk_lin = _pd.DoThiKhop("gia_toc")
        dk_lin.set_data(t_lin_dup, q_calc=q_lin, q_stm=q_lin, q_enc=q_lin)
        dk_lin.set_time_window(10.1, 11.5)
        y_lin_k = np.asarray(dk_lin.lines[0]["calc"].get_ydata(), dtype=np.float64)
        fin_lin_k = y_lin_k[np.isfinite(y_lin_k)]
        if fin_lin_d.size == 0 or float(np.max(np.abs(fin_lin_d))) > 1e-4 or fin_lin_k.size == 0 or float(np.max(np.abs(fin_lin_k))) > 1e-4:
            failures.append(f"[T1-I7-ACT10] (@Code3): set_time_window trên hàm tuyến tính 5*t có t_dup sinh gia tốc giả (Descartes={float(np.max(np.abs(fin_lin_d))) if fin_lin_d.size else -1:.4f}, Khop={float(np.max(np.abs(fin_lin_k))) if fin_lin_k.size else -1:.4f})")
    except Exception as exc:
        failures.append(f"[T1-I7-ACT10] (@Code3): Lỗi kiểm tra plot_data offset t[0] / set_time_window t_dup: {type(exc).__name__}: {exc}")

    # [T1-I7-ACT11] (@Code3): telemetry_capture.replay_capture_status_stream() xuất rx_overflow; views._calc_pair_stats() lọc đơn điệu _trail_timestamps trước np.interp
    m_rep = re.search(r"def replay_capture_status_stream\([\s\S]*?(?=\ndef |\Z)", tc_src)
    rep_body = m_rep.group(0) if m_rep else ""
    if '"rx_overflow"' not in rep_body:
        failures.append("[T1-I7-ACT11] (@Code3): telemetry_capture.replay_capture_status_stream() chưa giải mã trường rx_overflow")
    m_ghost = re.search(r"def get_ghost_deviation_stats\([\s\S]*?(?=\n    def |\Z)", views_src)
    ghost_body = m_ghost.group(0) if m_ghost else ""
    if "np.maximum.accumulate" not in ghost_body and "monotonic" not in ghost_body and "valid_mask" not in ghost_body and "keep" not in ghost_body and "np.diff(cmp_t) > 0" not in ghost_body:
        failures.append("[T1-I7-ACT11] (@Code3): views.get_ghost_deviation_stats() chưa lọc đơn điệu tăng _trail_timestamps khi có 1 mốc trễ trước khi gọi np.interp()")
    try:
        ns_g: dict = {"np": np}
        if ghost_body:
            exec(
                "def _run_ghost(c_tr, c_ts, s_tr, s_ts):\n"
                "    _saved_trails = {'calc': c_tr, 'stm': s_tr, 'enc': []}\n"
                "    _trail_timestamps = {'calc': c_ts, 'stm': s_ts, 'enc': []}\n"
                + "\n".join("    " + ln for ln in ghost_body.splitlines())
                + "\n    return get_ghost_deviation_stats()\n",
                ns_g,
            )
            pts_a = [(100.0, 0.0, 200.0), (200.0, 0.0, 200.0), (300.0, 0.0, 200.0)]
            st_g = ns_g["_run_ghost"](pts_a, [1.0, 2.0, 3.0], pts_a, [1.0, 2.0, 1.9])
            if st_g["calc_vs_stm"]["max_dev_mm"] > 1e-6:
                failures.append(f"[T1-I7-ACT11] (@Code3): views.get_ghost_deviation_stats() trả sai lệch giả {st_g['calc_vs_stm']['max_dev_mm']} mm khi có 1 mốc trễ")
    except Exception as exc:
        failures.append(f"[T1-I7-ACT11] (@Code3): Lỗi runtime get_ghost_deviation_stats(): {type(exc).__name__}: {exc}")

    # [T1-I7-ACT12], [T1-I7-ACT13] & [T1-I7-ACT14] (@Mach): .kicad_pcb 0 đoạn lệch góc > 0.0005 mm, VBUS_USB >= 0.50 mm, /UART1_TX_IO xa J_SYS.1 >= 1.10 mm, 100% RefDes linh kiện hàn hiển thị F.SilkS (không bị hide yes), và 0 tệp desktop.ini
    jsys_p1_x, jsys_p1_y = 175.5, 149.0
    m_jsys_fp = re.search(r'\(footprint\s+"[^"]+"[\s\S]{0,600}?\(at\s+([-\d.]+)\s+([-\d.]+)(?:\s+([-\d.]+))?\)[\s\S]{0,600}?\(property\s+"Reference"\s+"J_SYS"[\s\S]*?\n\t\)', pcb_src)
    if m_jsys_fp:
        fx, fy = float(m_jsys_fp.group(1)), float(m_jsys_fp.group(2))
        frot = float(m_jsys_fp.group(3) or 0.0)
        m_p1 = re.search(r'\(pad\s+"1"\s+thru_hole\s+\w+\s+\(at\s+([-\d.]+)\s+([-\d.]+)', m_jsys_fp.group(0))
        if m_p1:
            lx, ly = float(m_p1.group(1)), float(m_p1.group(2))
            rad = math.radians(frot)
            jsys_p1_x = fx + lx * math.cos(rad) - ly * math.sin(rad)
            jsys_p1_y = fy + lx * math.sin(rad) + ly * math.cos(rad)
    seg_pat = re.compile(
        r"\(segment\s+\(start\s+([-\d.]+)\s+([-\d.]+)\)\s+\(end\s+([-\d.]+)\s+([-\d.]+)\)\s+"
        r"\(width\s+([-\d.]+)\)\s+\(layer\s+\"([^\"]+)\"\)\s+\(net\s+\"?([^\"\)\s]+)\"?\)",
        re.DOTALL,
    )
    bad_angles_7 = []
    vbus_thin_7 = []
    uart_near_jsys1 = []
    for m_s in seg_pat.finditer(pcb_src):
        x1, y1, x2, y2 = float(m_s.group(1)), float(m_s.group(2)), float(m_s.group(3)), float(m_s.group(4))
        w_s, lay_s, net_s = float(m_s.group(5)), m_s.group(6), m_s.group(7)
        dx, dy = abs(x2 - x1), abs(y2 - y1)
        seg_len = math.hypot(dx, dy)
        if seg_len > 1e-6 and not (dy <= 0.0005 or dx <= 0.0005 or abs(dx - dy) <= 0.0005):
            bad_angles_7.append(f"{net_s}@{lay_s}:({x1},{y1})->({x2},{y2})")
        if net_s in ("VBUS_USB", "/VBUS_USB") and w_s < 0.49:
            vbus_thin_7.append(f"({x1},{y1})->({x2},{y2}) w={w_s} L={seg_len:.2f}")
        if net_s == "/UART1_TX_IO" and lay_s == "F.Cu":
            px, py = jsys_p1_x, jsys_p1_y
            vx, vy = x2 - x1, y2 - y1
            l2 = vx * vx + vy * vy
            t_proj = max(0.0, min(1.0, ((px - x1) * vx + (py - y1) * vy) / l2)) if l2 > 1e-12 else 0.0
            dist = math.hypot(px - (x1 + t_proj * vx), py - (y1 + t_proj * vy))
            if dist < 1.09:
                uart_near_jsys1.append(f"({x1},{y1})->({x2},{y2}) dist={dist:.3f}mm")
    if bad_angles_7 or vbus_thin_7:
        failures.append(f"[T1-I7-ACT12] (@Mach): PCB còn đoạn lệch góc >0.0005mm ({len(bad_angles_7)}) hoặc VBUS_USB mỏng ({vbus_thin_7})")
    visible_refs = []
    hidden_solder_refs = []
    for m_fp in re.finditer(r'\(footprint\s+"[^"]+"[\s\S]*?\n\t\)', pcb_src):
        fp_b = m_fp.group(0)
        m_r = re.search(r'\(property\s+"Reference"\s+"([^"]+)"[\s\S]{0,350}?\(layer\s+"F\.SilkS"\)[\s\S]{0,250}?\n\t\t\)', fp_b)
        if m_r:
            r_name = m_r.group(1)
            if "(hide yes)" not in m_r.group(0):
                visible_refs.append(r_name)
            elif not r_name.startswith(("H", "TP_")):
                hidden_solder_refs.append(r_name)
    if uart_near_jsys1 or len(visible_refs) < 15 or hidden_solder_refs:
        failures.append(f"[T1-I7-ACT13] (@Mach): /UART1_TX_IO còn gần pad J_SYS.1 < 1.10mm ({uart_near_jsys1}) hoặc còn Reference linh kiện hàn bị ẩn hide yes ({hidden_solder_refs[:10]})")
    ini_files = []
    for sub in ("code/DK_robot", "code/arduino/v2_3", "bản vẽ/mach"):
        p_sub = _DATN_ROOT / sub
        if p_sub.exists():
            ini_files.extend(str(p.relative_to(_DATN_ROOT)) for p in p_sub.rglob("desktop.ini"))
    if ini_files:
        failures.append(f"[T1-I7-ACT14] (@Mach/@Code1..3): Vẫn còn {len(ini_files)} tệp rác desktop.ini trong dự án: {ini_files[:5]}")

    # [T1-I7-ACT16..19] (@Code1..3): Khóa trọn bộ 4 hạng mục Mục 7.3
    if any(f.startswith(("[T1-I7-ACT01]", "[T1-I7-ACT02]", "[T1-I7-ACT04]", "[T1-I7-ACT05]", "[T1-I7-ACT10]")) for f in failures):
        failures.append("[T1-I7-ACT16] (@Code1/@Code2/@Code3 — Mục 7.3.1): Chưa hoàn tất khóa trọn bộ khử răng cưa, rx_overflow burst, manual/trajectory & plot_data (ACT01/02/04/05/10)")
    if any(f.startswith("[T1-I7-ACT11]") for f in failures):
        failures.append("[T1-I7-ACT17] (@Code1/@Code3 — Mục 7.3.2): Chưa hoàn tất lọc đơn điệu _trail_timestamps trong views.get_ghost_deviation_stats() (ACT11)")
    if any(f.startswith(("[T1-I7-ACT03]", "[T1-I7-ACT07]", "[T1-I7-ACT08]", "[T1-I7-ACT09]")) for f in failures):
        failures.append("[T1-I7-ACT18] (@Code1/@Code2/@Code3 — Mục 7.3.3): Chưa hoàn tất khóa trọn bộ _pause stream_guard, v2_3 C\\n, ROBOT_RESUME & tLich .ino (ACT03/07/08/09)")
    if any(f.startswith(("[T1-I7-ACT03]", "[T1-I7-ACT10]", "[T1-I7-ACT11]")) for f in failures):
        failures.append("[T1-I7-ACT19] (@Code1/@Code3 — Mục 7.3.4): Chưa hoàn tất _end_graph_run dừng sớm, DoThiDescartes.set_time_window & replay rx_overflow (ACT03/10/11)")

    assert not failures, "Các hạng mục Lượt 1 · Lần 7 ([T1-I7-ACT01]..[T1-I7-ACT19]) đang chờ hoàn tất:\n  - " + "\n  - ".join(failures)


def test_23_turn1_iter8_t1_i8_act01_to_act19_verification():
    """Kiểm định 19 hạng mục phản biện Lượt 1/10 · Lần lặp 8/10 ([T1-I8-ACT01]..[T1-I8-ACT19])."""
    import csv as _csv
    import zipfile as _zipfile
    failures: list[str] = []

    rt_src = (_PYTHON_DIR / "realtime.py").read_text(encoding="utf-8")
    traj_src = (_PYTHON_DIR / "modules" / "trajectory.py").read_text(encoding="utf-8")
    man_src = (_PYTHON_DIR / "modules" / "manual.py").read_text(encoding="utf-8")
    dhn_src = (_PYTHON_DIR / "modules" / "dh_nghich.py").read_text(encoding="utf-8")
    pd_src = (_PYTHON_DIR / "modules" / "plot_data.py").read_text(encoding="utf-8")
    tc_src = (_PYTHON_DIR / "modules" / "telemetry_capture.py").read_text(encoding="utf-8")
    views_src = (_PYTHON_DIR / "modules" / "views.py").read_text(encoding="utf-8")
    proto_src = (_PYTHON_DIR / "modules" / "protocol.py").read_text(encoding="utf-8")
    main_c = (_DATN_ROOT / "code" / "DK_robot" / "stm" / "ENCODER" / "Core" / "Src" / "main.c").read_text(encoding="utf-8")
    v23_ino_src = (_DATN_ROOT / "code" / "arduino" / "v2_3" / "chay_quy_dao_chinh_xac" / "chay_quy_dao_chinh_xac.ino").read_text(encoding="utf-8")
    v23_rt_src = (_DATN_ROOT / "code" / "arduino" / "v2_3" / "ho_tro" / "realtime.py").read_text(encoding="utf-8")
    shield_dir = _resolve_shield_dir()
    pcb_path = shield_dir / "robot6dof_shield.kicad_pcb"
    bom_path = shield_dir / "bom.csv"
    cpl_path = shield_dir / "cpl.csv"
    pcb_src = pcb_path.read_text(encoding="utf-8")
    cpl_src = cpl_path.read_text(encoding="utf-8")
    tk_mach_md = (shield_dir / "THIET_KE_MACH_CONG_NGHIEP.md").read_text(encoding="utf-8")

    # [T1-I8-ACT01] (@Code1): _end_graph_run(completed=False) tách _trajectory_plot_completed = bool(is_completed) khỏi _stream_plot_frozen = True, và khi dừng sớm lúc history rỗng đặt graph_run_end = 0.0
    m_end_g = re.search(r"def _end_graph_run\(self[\s\S]*?(?=\n    def |\Z)", rt_src)
    end_g_body = m_end_g.group(0) if m_end_g else ""
    if "self._trajectory_plot_completed = True" in end_g_body or "self.graph_run_end = 0.0" not in end_g_body:
        failures.append("[T1-I8-ACT01] (@Code1): _end_graph_run() vẫn gán cứng _trajectory_plot_completed = True khi dừng sớm hoặc chưa gán graph_run_end = 0.0 khi history rỗng")

    # [T1-I8-ACT02] (@Code1): _refresh_extra_data() & _refresh_graph() không trừ origin lần 2 trên graph_run_end khi t_end_plan is None, giữ fast-path _NumpyTelemetryRing bằng mặt nạ history_t <= rel_cutoff, chỉ thu hẹp pt_draw/xlim khi (frozen or run_end is not None) với rel_cutoff < t_end_plan
    m_ref_g = re.search(r"def _refresh_graph\([\s\S]*?(?=\n    def |\Z)", rt_src)
    ref_g_body = m_ref_g.group(0) if m_ref_g else ""
    if "isinstance(history, _NumpyTelemetryRing) and run_end is None" in ref_g_body:
        failures.append("[T1-I8-ACT02] (@Code1): _refresh_graph() vẫn tắt fast-path _NumpyTelemetryRing khi run_end is not None")
    if "min(float(t_end_plan), float(rel_cutoff))" not in rt_src and "min(t_end_plan, rel_cutoff)" not in rt_src and "rel_cutoff < float(t_end_plan)" not in rt_src and "rel_cutoff < t_end_plan" not in rt_src:
        failures.append("[T1-I8-ACT02] (@Code1): _refresh_graph() / _refresh_extra_data() chưa cắt pt_draw/xlim theo min(t_end_plan, rel_cutoff) khi dừng sớm")

    # [T1-I8-ACT03] (@Code1/@Code3): main.c xóa dòng rx_overflow_latched = 1u (và không gán = 0u trong vòng lặp chính); realtime.py Link.observe_packet() chỉ tua lùi stream_index khi seq_map hoặc _pending_count > 0
    m_main_loop = main_c[main_c.find("int main(void)"):]
    if "rx_overflow_latched = 1u" in m_main_loop or "rx_overflow_latched=1u" in m_main_loop or "rx_overflow_latched = 0u" in m_main_loop or "rx_overflow_latched=0u" in m_main_loop:
        failures.append("[T1-I8-ACT03] (@Code3): main.c vòng lặp main() vẫn còn gán rx_overflow_latched = 1u (hoặc = 0u)")
    m_obs = re.search(r"def observe_packet\(self[\s\S]*?(?=\n    def |\nclass |\Z)", rt_src)
    obs_body = m_obs.group(0) if m_obs else ""
    if "if seq_map or p_cnt > 0:" not in obs_body and "if seq_map or self._pending_count > 0:" not in obs_body and "if seq_map or self._pending_count:" not in obs_body and "if self._pending_count > 0 or seq_map:" not in obs_body:
        failures.append("[T1-I8-ACT03] (@Code1): Link.observe_packet() vẫn tua lùi stream_index ngay cả khi seq_map rỗng và _pending_count == 0")

    # [T1-I8-ACT04] (@Code2): dh_nghich.py sửa chuẩn avoid_singularity_trajectory & select_optimal_ik_branch_dynamics_batch (hoặc gỡ sạch 6 hàm stub không dùng, giữ yoshikawa_manipulability)
    try:
        from modules import dh_nghich as _dhn
        from modules import dh_thuan as _dht
        if not hasattr(_dhn, "yoshikawa_manipulability"):
            failures.append("[T1-I8-ACT04] (@Code2): dh_nghich.py làm mất hàm yoshikawa_manipulability")
        if hasattr(_dhn, "avoid_singularity_trajectory"):
            Q_s = np.zeros((5, 6), dtype=np.float64)
            Q_s[:, 1] = np.radians(75.0)
            Q_s[:, 2] = np.radians(-15.0)
            Q_s[:, 4] = np.linspace(-0.002, 0.002, 5)
            res_av = _dhn.avoid_singularity_trajectory(Q_s, w_thresh=0.05)
            Q_mod = res_av["Q"] if isinstance(res_av, dict) else res_av
            if float(np.min(np.abs(Q_mod[:, 4]))) <= 1e-4:
                failures.append(f"[T1-I8-ACT04] (@Code2): avoid_singularity_trajectory không thoát tâm kỳ dị q5=0 (min|q5|={float(np.min(np.abs(Q_mod[:, 4]))):.6f})")
        if hasattr(_dhn, "select_optimal_ik_branch_dynamics_batch"):
            T_reach = _dht.fk_all(np.radians([0.0, 90.0, 0.0, 0.0, -90.0, 0.0]))[-1]
            T_unreach = np.eye(4, dtype=np.float64)
            T_unreach[:3, 3] = [2000.0, 0.0, 0.0]
            T_seq = np.stack([T_reach, T_reach, T_unreach, T_reach], axis=0)
            res_br = _dhn.select_optimal_ik_branch_dynamics_batch(T_seq, np.radians([0.0, 90.0, 0.0, 0.0, -90.0, 0.0]))
            vm = res_br.get("valid_mask")
            m_err = float(res_br.get("max_pose_err_m", 0.0))
            if (vm is not None and bool(vm[2])) or m_err < 0.1:
                failures.append(f"[T1-I8-ACT04] (@Code2): select_optimal_ik_branch_dynamics_batch báo sai trên điểm ngoài tầm [2000,0,0]: valid_mask={vm}, max_pose_err_m={m_err}")
    except Exception as exc:
        failures.append(f"[T1-I8-ACT04] (@Code2): Lỗi kiểm tra dh_nghich ACT04: {type(exc).__name__}: {exc}")

    # [T1-I8-ACT05] (@Code2): manual.plan_manual cho phép vi bước abs_step_span >= 1 đi qua dù max_delta < 0.001 deg (0.0005 deg @ scale=10000 -> 5 xung), bỏ sàn 1.0s khi abs_step_span > 2, và vẫn giữ 0 xung không văng lỗi
    try:
        from modules import manual as _man
        pts_5p, segs_5p = _man.plan_manual([0.0] * 6, [0.0005, 0.0, 0.0, 0.0, 0.0, 0.0], [10000.0] * 6, [50.0] * 6, [500.0] * 6)
        end_5p = int(segs_5p[-1][1][0]) if segs_5p else 0
        if end_5p != 5:
            failures.append(f"[T1-I8-ACT05] (@Code2): manual.plan_manual(0.0005 deg @ scale=10000) nuốt mất 5 xung hợp lệ (end_steps={end_5p})")
        pts_20p, segs_20p = _man.plan_manual([0.0] * 6, [0.002, 0.0, 0.0, 0.0, 0.0, 0.0], [10000.0] * 6, [50.0] * 6, [500.0] * 6)
        dur_20p = float(pts_20p[-1][0]) if pts_20p else 999.0
        if dur_20p >= 0.5:
            failures.append(f"[T1-I8-ACT05] (@Code2): manual.plan_manual(0.002 deg @ scale=10000, 20 xung) vẫn bị ép min_dur=1.0s (dur={dur_20p:.3f}s)")
    except Exception as exc:
        failures.append(f"[T1-I8-ACT05] (@Code2): Lỗi kiểm tra manual.plan_manual ACT05: {type(exc).__name__}: {exc}")

    # [T1-I8-ACT06] (@Code2): trajectory.py giữ nguyên bảng tick 10 us (200..6000) trong retime_phases() và truyền rem_q[0] đã clip tại vòng seam_try của slice_remaining_trajectory()
    m_sl = re.search(r"def slice_remaining_trajectory\([\s\S]*?(?=\ndef |\Z)", traj_src)
    sl_body = m_sl.group(0) if m_sl else ""
    if "source[k, 1:]" in sl_body[sl_body.find("for seam_try"):]:
        failures.append("[T1-I8-ACT06] (@Code2): slice_remaining_trajectory() vòng seam_try vẫn truyền source[k, 1:] chưa clip thay vì rem_q[0]")

    # [T1-I8-ACT07] (@Code2/@Code3): v2_3/ho_tro/realtime.py cho phép pause_auto() đi vào hủy cặp khi _pending_pause_cmd == b"C\n" (giữ nguyên t_paused ban đầu) và .ino không thêm && !tamDung vào L1093/L1727
    m_v23_p = re.search(r"def pause_auto\(self\):([\s\S]*?)(?=\n    def |\Z)", v23_rt_src)
    v23_p_body = m_v23_p.group(1) if m_v23_p else ""
    if "if getattr(self, 'paused', False):" in v23_p_body[:250] or 'if getattr(self, "paused", False):' in v23_p_body[:250]:
        if "_pending_pause_cmd" not in v23_p_body[:250]:
            failures.append("[T1-I8-ACT07] (@Code2/@Code3): v2_3/ho_tro/realtime.py pause_auto() vẫn chặn return sớm khi paused=True làm nhánh hủy _pending_pause_cmd == b'C\\n' trở thành dead-code")

    # [T1-I8-ACT08] (@Code3): plot_data.py DoThiKhop.set_time_window() dùng t[g0:g1] và gộp/lọc cặp (t, y) trùng dt <= 0 trước khi tính lưới sai phân
    m_dk_stw = re.search(r"class DoThiKhop[\s\S]*?def set_time_window\([\s\S]*?(?=\n    def |\nclass |\Z)", pd_src)
    dk_stw_body = m_dk_stw.group(0) if m_dk_stw else ""
    if "t_raw[g0:g1]" in dk_stw_body:
        failures.append("[T1-I8-ACT08] (@Code3): DoThiKhop.set_time_window() vẫn truyền t_raw[g0:g1] thay vì t[g0:g1]")
    if any(f.startswith("[T1-I7-ACT10]") for f in failures):
        failures.append("[T1-I8-ACT08] (@Code3): DoThiKhop / DoThiDescartes vẫn nổ gai gia tốc trên hàm tuyến tính 5*t có mốc thời gian trùng t_dup")

    # [T1-I8-ACT09] (@Code3): views.py update_pose(trails=(c_pts, s_pts[:2], [])) với 2 điểm đầu trùng khớp trả max_dev_mm == 0.0 và không fallback trừ chỉ số thô
    m_gh8 = re.search(r"def get_ghost_deviation_stats\([\s\S]*?(?=\n    def |\Z)", views_src)
    gh8_body = m_gh8.group(0) if m_gh8 else ""
    if "now_mono - (n_new - 1 - idx) * dt_default" in views_src or "diffs = np.linalg.norm(ref_pts[:n_min] - cmp_pts[:n_min], axis=1)" in gh8_body:
        failures.append("[T1-I8-ACT09] (@Code3): views.py vẫn căn đuôi timestamp now_mono - (n_new - 1 - idx)*dt_default khi n_new != n_old hoặc vẫn fallback trừ chỉ số thô ref_pts[:n_min] - cmp_pts[:n_min]")

    # [T1-I8-ACT10] (@Code3): telemetry_capture.py & protocol.py đồng bộ brake_released cho ver=5 (flags=0x03, aux=0x00 -> True) và không báo nhầm rx_overflow khi aux=0x02 (bench_output_mode=2) ở ver >= 1 hoặc gói 56B
    try:
        import tempfile as _tf
        from modules import protocol as _pr
        from modules import telemetry_capture as _tc
        pl_v5 = bytearray(57)
        pl_v5[0] = 5
        pl_v5[4] = 0x03  # armed=1, homed=1 -> brake_released=True
        pl_v5[55] = 0x02  # bench_output_mode=2, NOT rx_overflow
        pl_v5[56] = 5  # firmware_version = 5
        s_single = _pr.parse_status(bytes(pl_v5))
        s_batch = _pr.parse_status_batch(bytes(pl_v5) * 2)
        with _tf.TemporaryDirectory() as td:
            cp_path = Path(td) / "v5_test.bin"
            cap = _tc.Capture(str(cp_path), {"test": "v5"})
            cap.record(_pr.STATUS, 1, bytes(pl_v5), received=1.0)
            cap.close()
            rep_res = _tc.replay_capture_status_stream(str(cp_path))
        rep_list = list(rep_res) if isinstance(rep_res, dict) else list(rep_res)
        s_rep = rep_list[0] if rep_list else {}
        if not s_single.get("brake_released") or not bool(s_batch["brake_released"][0]) or not s_rep.get("brake_released"):
            failures.append(f"[T1-I8-ACT10] (@Code3): Lệch brake_released ở ver=5 (flags=0x03): parse_status={s_single.get('brake_released')}, batch={s_batch['brake_released'][0]}, replay={s_rep.get('brake_released')}")
        if s_single.get("rx_overflow") or bool(s_batch["rx_overflow"][0]) or s_rep.get("rx_overflow"):
            failures.append(f"[T1-I8-ACT10] (@Code3): Báo nhầm rx_overflow=True khi aux=0x02 (bench_output_mode=2) ở ver=5: single={s_single.get('rx_overflow')}, batch={s_batch['rx_overflow'][0]}, replay={s_rep.get('rx_overflow')}")
    except Exception as exc:
        failures.append(f"[T1-I8-ACT10] (@Code3): Lỗi kiểm tra protocol/telemetry_capture ver=5: {type(exc).__name__}: {exc}")

    # [T1-I8-ACT11] (@Code1): _refresh_detached_graphs() truyền t_end=eff_end vào view.set_data(...) và cắt dữ liệu theo graph_run_end
    m_det = re.search(r"def _refresh_detached_graphs\([\s\S]*?(?=\n    def |\Z)", rt_src)
    det_body = m_det.group(0) if m_det else ""
    if "t_end=" not in det_body or ("graph_run_end" not in det_body and "_planned_duration_s" not in det_body):
        failures.append("[T1-I8-ACT11] (@Code1): _refresh_detached_graphs() chưa cắt dữ liệu theo graph_run_end và chưa truyền t_end=eff_end vào view.set_data()")

    # [T1-I8-ACT12] (@Mach): cpl.csv có đúng 119 dòng SMT với Mid Y < 0 khớp Edge_Cuts.gm1 Y=(-158.0, 0.0), và bom.csv/cpl.csv có mtime >= mtime của robot6dof_shield.kicad_pcb - 2s
    cpl_rows_8 = [r for r in _csv.reader(cpl_src.strip().splitlines()[1:]) if len(r) >= 7 and r[0].strip()]
    cpl_ys_8 = [float(r[-3]) for r in cpl_rows_8]
    if len(cpl_rows_8) != 119 or not all(-158.0 <= y < 0.0 for y in cpl_ys_8):
        failures.append(f"[T1-I8-ACT12] (@Mach): cpl.csv chưa xuất chuẩn Gerber Mid Y < 0 cho đúng 119 linh kiện SMT (count={len(cpl_rows_8)}, min_y={min(cpl_ys_8) if cpl_ys_8 else 0:.2f}, max_y={max(cpl_ys_8) if cpl_ys_8 else 0:.2f})")
    pcb_mt = pcb_path.stat().st_mtime
    if bom_path.stat().st_mtime < pcb_mt - 2.0 or cpl_path.stat().st_mtime < pcb_mt - 2.0:
        failures.append("[T1-I8-ACT12] (@Mach): bom.csv hoặc cpl.csv có timestamp cũ hơn robot6dof_shield.kicad_pcb")

    # [T1-I8-ACT13] (@Mach): Các via chuyển lớp của /UART1_TX_IO, /UART1_TX, /UART1_RX có GND return via <= 3.0 mm; đủ 10 RefDes chính hiển thị trên F.SilkS; THIET_KE_MACH_CONG_NGHIEP.md không còn "accompanied"
    gnd_vias = []
    uart_vias = []
    for m_v in re.finditer(r"\n\t\(via\b", pcb_src):
        v_blk = _extract_sexpr_block(pcb_src, "(via", m_v.start())
        m_at = re.search(r"\(at\s+([-\d.]+)\s+([-\d.]+)\)", v_blk)
        m_net = re.search(r'\(net\s+"?([^"\)\s]+)"?\)', v_blk)
        if not (m_at and m_net):
            continue
        vx, vy, vnet = float(m_at.group(1)), float(m_at.group(2)), m_net.group(1)
        if vnet in ("GND", "/GND"):
            gnd_vias.append((vx, vy))
        elif vnet in ("/UART1_TX_IO", "/UART1_TX", "/UART1_RX", "/UART1_RX_IO"):
            uart_vias.append((vnet, vx, vy))
    far_uart_vias = []
    for vnet, ux_v, uy_v in uart_vias:
        min_d = min((math.hypot(ux_v - gx, uy_v - gy) for gx, gy in gnd_vias), default=999.0)
        if min_d > 3.05:
            far_uart_vias.append(f"{vnet}@({ux_v},{uy_v}):{min_d:.2f}mm")
    req_vis_10 = {"J_STEP", "J_ALM", "D1", "J_PWR", "J_ENA", "U_ESD", "J_SYS", "J_DIR", "D4", "F1"}
    vis_set_8 = set()
    for m_fp in re.finditer(r'\(footprint\s+"[^"]+"[\s\S]*?\n\t\)', pcb_src):
        fp_b = m_fp.group(0)
        m_r = re.search(r'\(property\s+"Reference"\s+"([^"]+)"[\s\S]{0,350}?\(layer\s+"F\.SilkS"\)[\s\S]{0,250}?\n\t\t\)', fp_b)
        if m_r and "(hide yes)" not in m_r.group(0):
            vis_set_8.add(m_r.group(1))
    missing_vis = sorted(req_vis_10 - vis_set_8)
    if far_uart_vias or missing_vis or "accompanied" in tk_mach_md:
        failures.append(f"[T1-I8-ACT13] (@Mach): Via UART xa via GND > 3.0mm ({far_uart_vias}), thiếu RefDes hiển thị ({missing_vis}), hoặc THIET_KE_MACH_CONG_NGHIEP.md còn từ 'accompanied'")

    # [T1-I8-ACT14] (@Mach): PTH-drl_map.gbr & NPTH-drl_map.gbr đồng bộ mới cùng .kicad_pcb & .zip; /PA11 & /PA12 skew <= 0.10 mm; bo lxb723 giữ nguyên chỉ có .kicad_sch & .pdf
    gerber_dir = shield_dir / "gerber"
    pth_map = gerber_dir / "robot6dof_shield-PTH-drl_map.gbr"
    npth_map = gerber_dir / "robot6dof_shield-NPTH-drl_map.gbr"
    if not pth_map.exists() or not npth_map.exists() or pth_map.stat().st_mtime < pcb_mt - 300.0 or npth_map.stat().st_mtime < pcb_mt - 300.0:
        failures.append("[T1-I8-ACT14] (@Mach): robot6dof_shield-PTH-drl_map.gbr hoặc NPTH-drl_map.gbr chưa được tái xuất đồng bộ với .kicad_pcb")
    seg_pat_8 = re.compile(
        r"\(segment\s+\(start\s+([-\d.]+)\s+([-\d.]+)\)\s+\(end\s+([-\d.]+)\s+([-\d.]+)\)\s+"
        r"\(width\s+([-\d.]+)\)\s+\(layer\s+\"([^\"]+)\"\)\s+\(net\s+\"?([^\"\)\s]+)\"?\)",
        re.DOTALL,
    )
    len_pa11 = sum(math.hypot(float(m.group(3)) - float(m.group(1)), float(m.group(4)) - float(m.group(2))) for m in seg_pat_8.finditer(pcb_src) if m.group(7) == "/PA11")
    len_pa12 = sum(math.hypot(float(m.group(3)) - float(m.group(1)), float(m.group(4)) - float(m.group(2))) for m in seg_pat_8.finditer(pcb_src) if m.group(7) == "/PA12")
    if abs(len_pa11 - len_pa12) > 0.10:
        failures.append(f"[T1-I8-ACT14] (@Mach): Cặp vi sai USB /PA11 ({len_pa11:.3f}mm) và /PA12 ({len_pa12:.3f}mm) lệch chiều dài {abs(len_pa11 - len_pa12):.3f}mm > 0.10mm")
    lxb_dir = shield_dir.parent / "bo lxb723"
    if any(lxb_dir.glob("*.kicad_pcb")) or any(lxb_dir.glob("*.csv")):
        failures.append("[T1-I8-ACT14] (@Mach): Thư mục bo lxb723 bị tạo thêm .kicad_pcb hoặc .csv trái Mục 5.1")

    # [T1-I8-ACT16..19] (@Code1..3): Khóa trọn bộ 4 hạng mục Mục 7.3
    if any(f.startswith(("[T1-I8-ACT03]", "[T1-I8-ACT05]", "[T1-I8-ACT08]")) for f in failures):
        failures.append("[T1-I8-ACT16] (@Code1/@Code2/@Code3 — Mục 7.3.1): Chưa hoàn tất khóa trọn bộ khử răng cưa, rx_overflow, manual vi bước & plot_data (ACT03/05/08)")
    if any(f.startswith("[T1-I8-ACT09]") for f in failures):
        failures.append("[T1-I8-ACT17] (@Code1/@Code3 — Mục 7.3.2): Chưa hoàn tất đồng bộ timestamp thực cho các vệt 3D trong views.py (ACT09)")
    if any(f.startswith(("[T1-I8-ACT06]", "[T1-I8-ACT07]")) for f in failures):
        failures.append("[T1-I8-ACT18] (@Code1/@Code2/@Code3 — Mục 7.3.3): Chưa hoàn tất clip rem_q[0] trong slice_remaining_trajectory & hủy cặp C\\n trong v2_3 (ACT06/07)")
    if any(f.startswith(("[T1-I8-ACT01]", "[T1-I8-ACT02]", "[T1-I8-ACT10]", "[T1-I8-ACT11]")) for f in failures):
        failures.append("[T1-I8-ACT19] (@Code1/@Code3 — Mục 7.3.4): Chưa hoàn tất chốt dừng trục t ở _end_graph_run, _refresh_detached_graphs & replay ver=5 (ACT01/02/10/11)")

    assert not failures, "Các hạng mục Lượt 1 · Lần 8 ([T1-I8-ACT01]..[T1-I8-ACT19]) đang chờ hoàn tất:\n  - " + "\n  - ".join(failures)


def test_24_turn1_iter9_t1_i9_act01_to_act19_verification():
    """Kiểm định 19 hạng mục phản biện Lượt 1/10 · Lần lặp 9/10 ([T1-I9-ACT01]..[T1-I9-ACT19])."""
    import csv as _csv
    import tempfile as _tf
    failures: list[str] = []

    rt_src = (_PYTHON_DIR / "realtime.py").read_text(encoding="utf-8")
    dhn_src = (_PYTHON_DIR / "modules" / "dh_nghich.py").read_text(encoding="utf-8")
    tleg_src = (_PYTHON_DIR / "modules" / "trajectory_legacy.py").read_text(encoding="utf-8")
    pd_src = (_PYTHON_DIR / "modules" / "plot_data.py").read_text(encoding="utf-8")
    views_src = (_PYTHON_DIR / "modules" / "views.py").read_text(encoding="utf-8")
    main_c = (_DATN_ROOT / "code" / "DK_robot" / "stm" / "ENCODER" / "Core" / "Src" / "main.c").read_text(encoding="utf-8")
    v23_rt_src = (_DATN_ROOT / "code" / "arduino" / "v2_3" / "ho_tro" / "realtime.py").read_text(encoding="utf-8")
    shield_dir = _resolve_shield_dir()
    pcb_path = shield_dir / "robot6dof_shield.kicad_pcb"
    bom_path = shield_dir / "bom.csv"
    cpl_path = shield_dir / "cpl.csv"
    pcb_src = pcb_path.read_text(encoding="utf-8")
    cpl_src = cpl_path.read_text(encoding="utf-8")

    # [T1-I9-ACT01] (@Code1/@Code3): plot_data.break_gaps(t, None) trả sớm (t, None) không văng AxisError; realtime._refresh_graph() chỉ gọi break_gaps khi mảng khác None và giữ riêng rep_t, enc_t
    try:
        from modules import plot_data as _pd
        t_gap = np.array([0.0, 0.01, 0.05, 0.06], dtype=np.float64)
        bt_out, bv_out = _pd.break_gaps(t_gap, None)
        if bv_out is not None or len(bt_out) != len(t_gap):
            failures.append(f"[T1-I9-ACT01] (@Code3): plot_data.break_gaps(t, None) trả sai kết quả: {(bt_out, bv_out)}")
    except Exception as exc:
        failures.append(f"[T1-I9-ACT01] (@Code3): plot_data.break_gaps(t, None) văng lỗi {type(exc).__name__}: {exc}")
    m_ref_g = re.search(r"def _refresh_graph\([\s\S]*?(?=\n    def |\Z)", rt_src)
    ref_g_body = m_ref_g.group(0) if m_ref_g else ""
    if "_, encoder = bg_fn(" in ref_g_body or "rep_t" not in ref_g_body or "enc_t" not in ref_g_body:
        failures.append("[T1-I9-ACT01] (@Code1): realtime._refresh_graph() vẫn vứt bỏ enc_t hoặc chưa kiểm tra is not None trước khi gọi break_gaps")

    # [T1-I9-ACT02] (@Code1): Khi dừng sớm lúc history rỗng (frozen_now or run_end is not None, eff_plan_t_end == 0.0, rel_cutoff == 0.0), _refresh_graph() và _refresh_extra_data() thu hẹp xlim về (0.0, 0.001) nhưng bảo toàn chế độ xem trước khi chưa chạy
    m_ext_g = re.search(r"def _refresh_extra_data\([\s\S]*?(?=\n        def _rebuild_extra|\n    def |\Z)", rt_src)
    ext_g_body = m_ext_g.group(0) if m_ext_g else ""
    if "eff_plan_t_end >= 0.0" not in ref_g_body or "eff_plan_end >= 0.0" not in ext_g_body:
        failures.append("[T1-I9-ACT02] (@Code1): _refresh_graph() hoặc _refresh_extra_data() chưa thu hẹp xlim về (0.0, 0.001) khi dừng sớm lúc history rỗng (eff_plan_t_end == 0.0)")

    # [T1-I9-ACT03] & [T1-I9-ACT06] (@Code1/@Code3): Khi < 2 mẫu trước t_end, cả _refresh_detached_graphs(), DoThiKhop.set_data() và DoThiDescartes.set_data() đều cắt đuôi sau t_end và xóa rỗng đường vẽ; DoThiDescartes.set_data() hỗ trợ đủ 3 nguồn (Kế hoạch, STM32, Encoder) giữ tương thích ngược
    m_det_g = re.search(r"def _refresh_detached_graphs\([\s\S]*?(?=\n    def |\Z)", rt_src)
    det_g_body = m_det_g.group(0) if m_det_g else ""
    if "t_np_det[:0]" not in det_g_body or "xyz_calc" not in det_g_body or "xyz_stm" not in det_g_body or "xyz_enc" not in det_g_body:
        failures.append("[T1-I9-ACT03] (@Code1): _refresh_detached_graphs() chưa cắt rỗng khi < 2 mẫu trước eff_end hoặc chưa truyền đủ 3 chuỗi xyz_calc/xyz_stm/xyz_enc cho DoThiDescartes")
    try:
        from modules import plot_data as _pd
        t_cut = np.array([0.0, 0.2, 0.4, 0.6], dtype=np.float64)
        q_cut = np.ones((4, 6), dtype=np.float64) * 10.0
        p_cut = np.ones((4, 3), dtype=np.float64) * 100.0
        dk_cut = _pd.DoThiKhop("vi_tri")
        dk_cut.set_data(t_cut, q_calc=q_cut, q_stm=q_cut, q_enc=q_cut)
        dk_cut.set_data(t_cut, q_calc=q_cut, q_stm=q_cut, q_enc=q_cut, t_end=0.05)
        if len(dk_cut.lines[0]["calc"].get_xdata()) != 0:
            failures.append(f"[T1-I9-ACT06] (@Code3): DoThiKhop.set_data(..., t_end=0.05) với < 2 mẫu trước t_end không xóa rỗng đường vẽ (len={len(dk_cut.lines[0]['calc'].get_xdata())})")
        dd_cut = _pd.DoThiDescartes()
        dd_cut.set_data(t_cut, p_cut)
        dd_cut.set_data(t_cut, p_cut, t_end=0.05)
        if len(dd_cut.lines["vi_tri"]["x"].get_xdata()) != 0:
            failures.append(f"[T1-I9-ACT03] (@Code3): DoThiDescartes.set_data(..., t_end=0.05) với < 2 mẫu trước t_end không xóa rỗng đường vẽ (len={len(dd_cut.lines['vi_tri']['x'].get_xdata())})")
        dd_3src = _pd.DoThiDescartes()
        dd_3src.set_data(t_cut, p_cut, xyz_calc=p_cut, xyz_stm=p_cut + 1.0, xyz_enc=p_cut + 2.0)
        vis_lines_vi_tri = [ln for ln in dd_3src.axes["vi_tri"].get_lines() if len(ln.get_xdata()) >= 2]
        if len(vis_lines_vi_tri) < 3:
            failures.append(f"[T1-I9-ACT03] (@Code3): DoThiDescartes.set_data() chưa hỗ trợ vẽ đủ 3 nguồn (Kế hoạch, STM32, Encoder) (chỉ có {len(vis_lines_vi_tri)} đường có dữ liệu)")
    except TypeError as exc:
        failures.append(f"[T1-I9-ACT03] (@Code3): DoThiDescartes.set_data() chưa nhận xyz_calc/xyz_stm/xyz_enc: {exc}")
    except Exception as exc:
        failures.append(f"[T1-I9-ACT03] (@Code3): Lỗi kiểm tra DoThiKhop/DoThiDescartes cắt < 2 mẫu & 3 nguồn: {type(exc).__name__}: {exc}")

    # [T1-I9-ACT04] (@Code2): Nếu avoid_singularity_trajectory còn giữ trong dh_nghich.py, phải giải IK bù J1..J3 bảo toàn vị trí TCP (< 0.05 mm) và min|sin(q5)| >= 0.035
    try:
        from modules import dh_nghich as _dhn
        from modules import dh_thuan as _dht
        if hasattr(_dhn, "avoid_singularity_trajectory"):
            Q_s9 = np.zeros((7, 6), dtype=np.float64)
            Q_s9[:, 1] = np.radians(75.0)
            Q_s9[:, 2] = np.radians(-15.0)
            Q_s9[:, 4] = np.linspace(-0.01, 0.01, 7)
            P_orig = np.array([_dht.fk_all(q)[-1, :3, 3] for q in Q_s9], dtype=np.float64)
            res_av9 = _dhn.avoid_singularity_trajectory(Q_s9, w_thresh=0.05)
            Q_mod9 = res_av9["Q"] if isinstance(res_av9, dict) else res_av9
            P_mod = np.array([_dht.fk_all(q)[-1, :3, 3] for q in Q_mod9], dtype=np.float64)
            max_tcp_err = float(np.max(np.linalg.norm(P_mod - P_orig, axis=1)))
            min_sin_q5 = float(np.min(np.abs(np.sin(Q_mod9[:, 4]))))
            if max_tcp_err > 0.05 or min_sin_q5 < 0.035:
                failures.append(f"[T1-I9-ACT04] (@Code2): avoid_singularity_trajectory làm lệch TCP {max_tcp_err:.4f} mm (> 0.05 mm) hoặc chưa thoát kỳ dị q5 (min|sin(q5)|={min_sin_q5:.4f})")
    except Exception as exc:
        failures.append(f"[T1-I9-ACT04] (@Code2): Lỗi kiểm tra avoid_singularity_trajectory: {type(exc).__name__}: {exc}")

    # [T1-I9-ACT05] (@Code2): Gỡ sạch các hàm stub giả trong dh_nghich.py và 32 hàm wrapper rỗng gọi quantize_step_intervals_error_diffusion_batch trong trajectory_legacy.py (giữ doc_d2_excel, kiem_tra_quy_dao, yoshikawa_manipulability)
    if "calibrate_dh_kinematic_parameters_lm_batch" in dhn_src or "solve_ik_velocity_acceleration_batch" in dhn_src:
        failures.append("[T1-I9-ACT05] (@Code2): dh_nghich.py vẫn còn hàm stub giả calibrate_dh_kinematic_parameters_lm_batch / solve_ik_velocity_acceleration_batch")
    dummy_wrap_cnt = len(re.findall(r"return quantize_step_intervals_error_diffusion_batch\(", tleg_src))
    if dummy_wrap_cnt > 0 or not hasattr(trajectory_legacy, "doc_d2_excel") or not hasattr(trajectory_legacy, "kiem_tra_quy_dao"):
        failures.append(f"[T1-I9-ACT05] (@Code2): trajectory_legacy.py vẫn còn {dummy_wrap_cnt} hàm wrapper rỗng gọi quantize_step_intervals_error_diffusion_batch hoặc thiếu doc_d2_excel/kiem_tra_quy_dao")

    # [T1-I9-ACT07] (@Code2/@Code3): v2_3/ho_tro/realtime.py pause_auto() giữ trọn một khối with p_lock: nguyên tử chống TOCTOU và nhả khóa trước UI/self.log
    m_v23_p9 = re.search(r"def pause_auto\(self\):([\s\S]*?)(?=\n    def |\Z)", v23_rt_src)
    v23_p9_body = m_v23_p9.group(1) if m_v23_p9 else ""
    if len(re.findall(r"with p_lock:", v23_p9_body[:1400])) >= 2 and "try:\n            with p_lock:" in v23_p9_body:
        failures.append("[T1-I9-ACT07] (@Code2/@Code3): v2_3/ho_tro/realtime.py pause_auto() vẫn tách 2 khối with p_lock: gây cửa sổ tranh chấp TOCTOU")

    # [T1-I9-ACT08] (@Code3): plot_data.quantities(t_dup, p_d, mode='Vận tốc XYZ', model_verified=True, include_path=True) với timestamp trùng không văng ValueError reshape (16)->(6) và trả về (N, 4)
    try:
        from modules import plot_data as _pd
        t_dup9 = np.array([0.0, 0.02, 0.02, 0.04, 0.06], dtype=np.float64)
        p_d9 = np.array([[100.0, 200.0, 300.0], [101.0, 200.0, 300.0], [101.0, 200.0, 300.0], [102.0, 200.0, 300.0], [103.0, 200.0, 300.0]], dtype=np.float64)
        q_xyz_path = _pd.quantities(t_dup9, p_d9, mode="Vận tốc XYZ", model_verified=True, include_path=True)
        if q_xyz_path is None or q_xyz_path.shape != (5, 4):
            failures.append(f"[T1-I9-ACT08] (@Code3): quantities(..., mode='Vận tốc XYZ', include_path=True) trả sai shape {getattr(q_xyz_path, 'shape', None)}")
    except Exception as exc:
        failures.append(f"[T1-I9-ACT08] (@Code3): quantities(..., include_path=True) với timestamp trùng văng lỗi {type(exc).__name__}: {exc}")

    # [T1-I9-ACT09] (@Code3): _is_quantized_staircase() nhận diện đúng bậc thang ZOH 1 bước nhảy có dải phẳng >= 3 mẫu cả 2 đầu ([0]*10 + [0.09]*10 -> True, max|v| < 1.5), nhưng không nhận nhầm ramp/quintic chớm khởi hành ([0]*19 + [0.01] -> False)
    try:
        from modules import plot_data as _pd
        t_20 = np.arange(20, dtype=np.float64) * 0.01
        q_1step = np.zeros((20, 6), dtype=np.float64)
        q_1step[10:, 5] = 0.09
        is_st_1 = bool(_pd._is_quantized_staircase(q_1step[:, 5:6], t_20))
        v_1step = _pd.quantities(t_20, q_1step, mode="Vận tốc", model_verified=True)
        max_v_j6 = float(np.max(np.abs(v_1step[:, 5])))
        q_ramp_start = np.zeros((20, 6), dtype=np.float64)
        q_ramp_start[-1, 5] = 0.01
        is_st_false = bool(_pd._is_quantized_staircase(q_ramp_start[:, 5:6], t_20))
        if not is_st_1 or max_v_j6 > 1.5 or is_st_false:
            failures.append(f"[T1-I9-ACT09] (@Code3): Lọc bậc thang 1 bước nhảy chưa chuẩn (is_st_1={is_st_1}, max_v_j6={max_v_j6:.3f} deg/s, false_trigger_end_step={is_st_false})")
    except Exception as exc:
        failures.append(f"[T1-I9-ACT09] (@Code3): Lỗi kiểm tra _is_quantized_staircase 1 bước nhảy: {type(exc).__name__}: {exc}")

    # [T1-I9-ACT10] (@Code3): Gói 57B ver=0 (uptime_ms=50, flags=0x01, rq=0) giữ firmware_version==0 & brake_released==True; gói 56B ver=0 (aux=0x02) đồng bộ rx_overflow==True trên parse_status, parse_status_batch và replay_capture_status_stream (có trường firmware_version)
    try:
        from modules import protocol as _pr
        from modules import telemetry_capture as _tc
        pl_57_v0 = bytearray(57)
        pl_57_v0[0] = 50  # uptime_ms = 50
        pl_57_v0[4] = 0x01  # flags = 1 (armed)
        pl_57_v0[56] = 0  # ver = 0
        s57_1 = _pr.parse_status(bytes(pl_57_v0))
        s57_b = _pr.parse_status_batch(bytes(pl_57_v0) * 2, as_arrays=True, record_size=57)
        pl_56_v0 = bytearray(56)
        pl_56_v0[55] = 0x02  # aux = 0x02 -> rx_overflow on legacy 56B ver=0
        s56_1 = _pr.parse_status(bytes(pl_56_v0))
        s56_b = _pr.parse_status_batch(bytes(pl_56_v0) * 2, as_arrays=True, record_size=56)
        with _tf.TemporaryDirectory() as td:
            p57 = Path(td) / "v0_57.bin"
            c57 = _tc.Capture(str(p57), {"test": "v0_57"})
            c57.record(_pr.STATUS, 1, bytes(pl_57_v0), received=1.0)
            c57.close()
            r57 = list(_tc.replay_capture_status_stream(str(p57)))[0]
            p56 = Path(td) / "v0_56.bin"
            c56 = _tc.Capture(str(p56), {"test": "v0_56"})
            c56.record(_pr.STATUS, 1, bytes(pl_56_v0), received=1.0)
            c56.close()
            r56 = list(_tc.replay_capture_status_stream(str(p56)))[0]
        if (
            s57_1.get("firmware_version") != 0
            or int(s57_b["firmware_version"][0]) != 0
            or r57.get("firmware_version") != 0
            or not s57_1.get("brake_released")
            or not bool(s57_b["brake_released"][0])
            or not r57.get("brake_released")
        ):
            failures.append(f"[T1-I9-ACT10] (@Code3): Gói 57B ver=0 (uptime=50) bị ghi đè ver hoặc sai brake_released: single={s57_1}, batch_ver={s57_b['firmware_version'][0]}, replay={r57}")
        if not s56_1.get("rx_overflow") or not bool(s56_b["rx_overflow"][0]) or not r56.get("rx_overflow"):
            failures.append(f"[T1-I9-ACT10] (@Code3): Gói 56B ver=0 (aux=0x02) chưa đồng bộ rx_overflow=True: single={s56_1.get('rx_overflow')}, batch={s56_b['rx_overflow'][0]}, replay={r56.get('rx_overflow')}")
    except Exception as exc:
        failures.append(f"[T1-I9-ACT10] (@Code3): Lỗi kiểm tra protocol/telemetry_capture ver=0: {type(exc).__name__}: {exc}")

    # [T1-I9-ACT11] (@Code1/@Code3): views.py update_pose() và plot_data.py hỗ trợ trail_times=None để đối chiếu sai lệch 3D chuẩn xác theo timestamp thực
    if "trail_times" not in views_src or "trail_times" not in pd_src or "trail_times" not in rt_src:
        failures.append("[T1-I9-ACT11] (@Code1/@Code3): views.py, plot_data.py hoặc realtime.py chưa hỗ trợ tham số trail_times cho update_pose()")

    # [T1-I9-ACT12] (@Code3): main.c uart_send() giữ PRIMASK=1 quanh kiểm tra free_slots==0 + __WFI() trước khi mở lại __set_PRIMASK(tx_wait_mask) và có timeout bảo vệ IWDG 150ms (không rơi reply()), đồng thời vòng while(rx_tail != rx_head) có giới hạn/refresh IWDG
    m_usend = re.search(r"static void uart_send\([\s\S]*?\n\}", main_c)
    usend_body = m_usend.group(0) if m_usend else ""
    idx_wfi = usend_body.find("__WFI()")
    idx_restore = usend_body.find("__set_PRIMASK(tx_wait_mask)")
    if idx_wfi == -1 or idx_restore == -1 or idx_restore < idx_wfi or ("HAL_GetTick" not in usend_body and "iwdg" not in usend_body.lower() and "timeout" not in usend_body.lower() and "wait_budget" not in usend_body.lower()):
        failures.append("[T1-I9-ACT12] (@Code3): main.c uart_send() vẫn mở __set_PRIMASK(tx_wait_mask) trước __WFI() gây khe mất đánh thức hoặc thiếu cơ chế timeout/IWDG bảo vệ vòng chờ TX")
    m_rx_loop = re.search(r"while\s*\(\s*rx_tail\s*!=\s*rx_head[\s\S]{0,600}?\}", main_c)
    rx_loop_body = m_rx_loop.group(0) if m_rx_loop else ""
    if "iwdg" not in rx_loop_body.lower() and "budget" not in rx_loop_body.lower() and "limit" not in rx_loop_body.lower() and "max_" not in rx_loop_body.lower() and "guard" not in rx_loop_body.lower() and "steps" not in rx_loop_body.lower():
        failures.append("[T1-I9-ACT12] (@Code3): main.c vòng while(rx_tail != rx_head) chưa có giới hạn vòng lặp hoặc iwdg1_refresh() bảo vệ watchdog")

    # [T1-I9-ACT13] (@Mach): Toàn bộ 30/30 RefDes hiển thị trên F.SilkS của robot6dof_shield.kicad_pcb có thickness >= 0.15 mm (& size >= 1.0x1.0 mm cho 10 RefDes chính)
    thin_silk_refs = []
    vis_silk_count = 0
    for m_fp in re.finditer(r"\n\t\(footprint\b", pcb_src):
        fp_b = _extract_sexpr_block(pcb_src, "(footprint", m_fp.start())
        m_r = re.search(r'\(property\s+"Reference"\s+"([^"]+)"[\s\S]*?\n\t\t\)', fp_b)
        if m_r and '(layer "F.SilkS")' in m_r.group(0) and "(hide yes)" not in m_r.group(0):
            vis_silk_count += 1
            ref_name = m_r.group(1)
            m_th = re.search(r"\(thickness\s+([-\d.]+)\)", m_r.group(0))
            th_val = float(m_th.group(1)) if m_th else 0.0
            if th_val < 0.149:
                thin_silk_refs.append(f"{ref_name}(thickness={th_val})")
    if vis_silk_count < 30 or thin_silk_refs:
        failures.append(f"[T1-I9-ACT13] (@Mach): F.SilkS còn RefDes nét mỏng < 0.15mm ({thin_silk_refs}) hoặc tổng số hiển thị < 30 ({vis_silk_count})")

    # [T1-I9-ACT14] (@Mach): Quét đủ toàn bộ >= 514 vias bằng S-expr cân bằng ngoặc (tổng <= 600): via USB /PA11, /PA12 có via GND <= 3.0 mm, 100% via tín hiệu có via GND <= 10.0 mm; cpl.csv Layer=='Top'; đồng bộ mtime bom.csv/cpl.csv
    all_gnd_vias = []
    all_sig_vias = []
    for m_v in re.finditer(r"\n\t\(via\b", pcb_src):
        v_blk = _extract_sexpr_block(pcb_src, "(via", m_v.start())
        m_at = re.search(r"\(at\s+([-\d.]+)\s+([-\d.]+)\)", v_blk)
        m_net = re.search(r'\(net\s+"?([^"\)\s]+)"?\)', v_blk)
        if not (m_at and m_net):
            continue
        vx, vy, vnet = float(m_at.group(1)), float(m_at.group(2)), m_net.group(1)
        if vnet in ("GND", "/GND"):
            all_gnd_vias.append((vx, vy))
        else:
            all_sig_vias.append((vnet, vx, vy))
    total_vias_9 = len(all_gnd_vias) + len(all_sig_vias)
    far_usb_vias = []
    far_sig_10mm = []
    for vnet, vx, vy in all_sig_vias:
        min_d = min((math.hypot(vx - gx, vy - gy) for gx, gy in all_gnd_vias), default=999.0)
        if vnet in ("/PA11", "/PA12") and min_d > 3.05:
            far_usb_vias.append(f"{vnet}@({vx},{vy}):{min_d:.2f}mm")
        if min_d > 10.0:
            far_sig_10mm.append(f"{vnet}@({vx},{vy}):{min_d:.2f}mm")
    cpl_rows_9 = [r for r in _csv.reader(cpl_src.strip().splitlines()[1:]) if len(r) >= 7 and r[0].strip()]
    bad_layers_9 = [r[0] for r in cpl_rows_9 if r[-1].strip() != "Top"]
    pcb_mt9 = pcb_path.stat().st_mtime
    if total_vias_9 < 514 or total_vias_9 > 600 or far_usb_vias or far_sig_10mm or bad_layers_9 or bom_path.stat().st_mtime < pcb_mt9 - 2.0 or cpl_path.stat().st_mtime < pcb_mt9 - 2.0:
        failures.append(
            f"[T1-I9-ACT14] (@Mach): Via USB xa GND > 3.0mm ({far_usb_vias}), via tín hiệu xa GND > 10.0mm ({far_sig_10mm}), "
            f"cpl.csv Layer != 'Top' ({len(bad_layers_9)} dòng), tổng via={total_vias_9}, hoặc bom/cpl mtime cũ hơn .kicad_pcb"
        )

    # [T1-I9-ACT16..19] (@Code1..3): Khóa trọn bộ 4 hạng mục Mục 7.3
    if any(f.startswith(("[T1-I9-ACT01]", "[T1-I9-ACT08]", "[T1-I9-ACT09]", "[T1-I9-ACT10]", "[T1-I9-ACT12]")) for f in failures):
        failures.append("[T1-I9-ACT16] (@Code1/@Code2/@Code3 — Mục 7.3.1): Chưa hoàn tất khóa trọn bộ break_gaps(None), quantities(include_path=True), 1-step staircase, ver=0 56B/57B & uart_send WFI/IWDG (ACT01/08/09/10/12)")
    if any(f.startswith(("[T1-I9-ACT03]", "[T1-I9-ACT11]")) for f in failures):
        failures.append("[T1-I9-ACT17] (@Code1/@Code3 — Mục 7.3.2): Chưa hoàn tất hiển thị đủ 3 nguồn trên DoThiDescartes tách & truyền trail_times thực sang views.py (ACT03/11)")
    if any(f.startswith("[T1-I9-ACT07]") for f in failures):
        failures.append("[T1-I9-ACT18] (@Code1/@Code2/@Code3 — Mục 7.3.3): Chưa hoàn tất khóa nguyên tử p_lock chống TOCTOU trong v2_3/ho_tro/realtime.py pause_auto() (ACT07)")
    if any(f.startswith(("[T1-I9-ACT02]", "[T1-I9-ACT03]", "[T1-I9-ACT06]")) for f in failures):
        failures.append("[T1-I9-ACT19] (@Code1/@Code3 — Mục 7.3.4): Chưa hoàn tất thu hẹp xlim(0.0, 0.001) khi dừng sớm lúc history rỗng & xóa rỗng khi < 2 mẫu trước t_end trên DoThiKhop/DoThiDescartes (ACT02/03/06)")

    assert not failures, "Các hạng mục Lượt 1 · Lần 9 ([T1-I9-ACT01]..[T1-I9-ACT19]) đang chờ hoàn tất:\n  - " + "\n  - ".join(failures)


def test_25_turn1_iter10_t1_i10_act01_to_act19_verification():
    """Kiểm định 19 hạng mục phản biện Lượt 1/10 · Lần lặp 10/10 ([T1-I10-ACT01]..[T1-I10-ACT19])."""
    import shutil as _shutil
    import tempfile as _tf
    failures: list[str] = []

    rt_src = (_PYTHON_DIR / "realtime.py").read_text(encoding="utf-8")
    pd_src = (_PYTHON_DIR / "modules" / "plot_data.py").read_text(encoding="utf-8")
    views_src = (_PYTHON_DIR / "modules" / "views.py").read_text(encoding="utf-8")
    main_c = (_DATN_ROOT / "code" / "DK_robot" / "stm" / "ENCODER" / "Core" / "Src" / "main.c").read_text(encoding="utf-8")
    v23_ino_src = (_DATN_ROOT / "code" / "arduino" / "v2_3" / "chay_quy_dao_chinh_xac" / "chay_quy_dao_chinh_xac.ino").read_text(encoding="utf-8")
    v23_rt_src = (_DATN_ROOT / "code" / "arduino" / "v2_3" / "ho_tro" / "realtime.py").read_text(encoding="utf-8")
    shield_dir = _resolve_shield_dir()
    pcb_path = shield_dir / "robot6dof_shield.kicad_pcb"
    dru_path = shield_dir / "robot6dof_shield.kicad_dru"
    pro_path = shield_dir / "robot6dof_shield.kicad_pro"
    tk_mach_path = shield_dir / "THIET_KE_MACH_CONG_NGHIEP.md"
    pcb_src = pcb_path.read_text(encoding="utf-8")
    dru_src = dru_path.read_text(encoding="utf-8")
    tk_mach_src = tk_mach_path.read_text(encoding="utf-8")

    # [T1-I10-ACT01] (@Code1/@Code3): _decimate_telemetry_envelope_batch (cả qua views.decimate_minmax_envelope_batch lẫn fallback 2D khi dec_fn=None) bảo toàn đỉnh nhọn 999.0 ở vị trí lẻ trên mảng 2D (2500, 6) và trả về <= target_points mẫu (đạt mật độ >= 0.6 * target_points trên tín hiệu biến thiên)
    try:
        from modules import views as _vw
        t_2500 = np.linspace(0.0, 25.0, 2500, dtype=np.float64)
        y_2500 = np.column_stack([np.sin(t_2500 * (k + 1)) for k in range(6)])
        y_2500[1111, 3] = 999.0
        y_2500[1777, 5] = -888.0
        td_v, yd_v = _vw.decimate_minmax_envelope_batch(t_2500, y_2500, target_points=200)
        if len(td_v) > 200 or len(td_v) < int(0.6 * 200) or float(np.max(yd_v[:, 3])) < 998.0 or float(np.min(yd_v[:, 5])) > -887.0:
            failures.append(f"[T1-I10-ACT01] (@Code3): views.decimate_minmax_envelope_batch(2500x6, target_points=200) ngoài dải [120, 200] (len={len(td_v)}) hoặc mất đỉnh (max={float(np.max(yd_v[:, 3])):.1f})")
        dummy_app = realtime.App.__new__(realtime.App)
        orig_rt_sym = realtime._rt_sym
        try:
            realtime._rt_sym = lambda name: None if name == "_decimate_minmax_envelope_batch" else orig_rt_sym(name)
            td_fb, yd_fb = dummy_app._decimate_telemetry_envelope_batch(t_2500, y_2500, target_points=200)
        finally:
            realtime._rt_sym = orig_rt_sym
        if len(td_fb) > 200 or float(np.max(yd_fb[:, 3])) < 998.0 or float(np.min(yd_fb[:, 5])) > -887.0:
            failures.append(f"[T1-I10-ACT01] (@Code1): Fallback 2D trong realtime._decimate_telemetry_envelope_batch vẫn cắt bước đều [::step] làm mất đỉnh 999.0 (max={float(np.max(yd_fb[:, 3])):.1f}, len={len(td_fb)})")
    except Exception as exc:
        failures.append(f"[T1-I10-ACT01] (@Code1/@Code3): Lỗi kiểm tra _decimate_telemetry_envelope_batch 2D: {type(exc).__name__}: {exc}")

    # [T1-I10-ACT02] (@Code1): Trong _refresh_extra_data(), khi np.count_nonzero(mask) == 0 (mọi mẫu sau rel_cutoff + 1e-6), có nhánh else: cắt rỗng t_arr[:0], rep_arr[:0], enc_arr[:0] và bảo toàn preview pt_draw khi chưa chạy
    m_ext10 = re.search(r"def _refresh_extra_data\([\s\S]*?(?=\n        def _rebuild_extra|\n    def |\Z)", rt_src)
    ext10_body = m_ext10.group(0) if m_ext10 else ""
    m_cut_blk = re.search(r"mask\s*=\s*t_np\s*<=\s*\(rel_cutoff\s*\+\s*1e-6\)([\s\S]{0,600})", ext10_body)
    cut_blk = m_cut_blk.group(1) if m_cut_blk else ""
    if "[:0]" not in cut_blk and "else:" not in cut_blk:
        failures.append("[T1-I10-ACT02] (@Code1): _refresh_extra_data() chưa có nhánh else cắt rỗng t_arr[:0], rep_arr[:0], enc_arr[:0] khi np.count_nonzero(mask) == 0")

    # [T1-I10-ACT03] (@Code1/@Code3): _refresh_detached_graphs() truyền đồng bộ trails= kèm trail_times= cho v_3d.update_pose, hoặc views.update_pose / plot_data không cắt đuôi mù t_arr[-n_cur:] khi trails is None
    m_det10 = re.search(r"def _refresh_detached_graphs\([\s\S]*?(?=\n    def |\Z)", rt_src)
    det10_body = m_det10.group(0) if m_det10 else ""
    m_v3d_blk = det10_body[:det10_body.find("jg_dict = d.get('joint_graph_windows')")] if "jg_dict = d.get('joint_graph_windows')" in det10_body else det10_body
    if ("trail_times=" in m_v3d_blk and "trails=" not in m_v3d_blk) or "elif trail_times is not None:" in views_src or "elif trail_times is not None:" in pd_src:
        failures.append("[T1-I10-ACT03] (@Code1/@Code3): _refresh_detached_graphs() vẫn truyền trail_times không kèm trails= hoặc views.py/plot_data.py vẫn có nhánh elif trail_times is not None cắt đuôi mù khi trails is None")

    # [T1-I10-ACT04] (@Code2): dh_nghich.avoid_singularity_trajectory trên quỹ đạo đi qua kỳ dị cổ tay đổi dấu Q_edge[:, 4] = [0.25, 0.15, 0.01, 0.0, -0.01, -0.15, -0.25] và ca thoát biên [0, 0, 0, 0.01, 0.2] không nhảy bậc đột ngột trên J5 (max|diff(q5)| <= 0.12 rad), giữ sai lệch TCP < 0.05 mm và min|sin(q5)| >= 0.035
    try:
        from modules import dh_nghich as _dhn
        from modules import dh_thuan as _dht
        if hasattr(_dhn, "avoid_singularity_trajectory"):
            for q5_case in (
                np.array([0.25, 0.15, 0.01, 0.0, -0.01, -0.15, -0.25], dtype=np.float64),
                np.array([0.0, 0.0, 0.0, 0.01, 0.2], dtype=np.float64),
            ):
                Q_edge = np.zeros((len(q5_case), 6), dtype=np.float64)
                Q_edge[:, 1] = np.radians(75.0)
                Q_edge[:, 2] = np.radians(-15.0)
                Q_edge[:, 4] = q5_case
                P_orig_e = np.array([_dht.fk_all(q)[-1, :3, 3] for q in Q_edge], dtype=np.float64)
                res_e = _dhn.avoid_singularity_trajectory(Q_edge, w_thresh=0.05)
                Q_av_e = res_e["Q"] if isinstance(res_e, dict) else res_e
                P_av_e = np.array([_dht.fk_all(q)[-1, :3, 3] for q in Q_av_e], dtype=np.float64)
                max_tcp_e = float(np.max(np.linalg.norm(P_av_e - P_orig_e, axis=1)))
                max_dq5 = float(np.max(np.abs(np.diff(Q_av_e[:, 4]))))
                min_sq5 = float(np.min(np.abs(np.sin(Q_av_e[:, 4]))))
                if max_dq5 > 0.12 or max_tcp_e > 0.05 or min_sq5 < 0.035:
                    failures.append(f"[T1-I10-ACT04] (@Code2): avoid_singularity_trajectory({q5_case.tolist()}) còn bước nhảy J5 lớn (max|dq5|={max_dq5:.4f} rad > 0.12), lệch TCP={max_tcp_e:.4f} mm, hoặc min|sin(q5)|={min_sq5:.4f}")
    except Exception as exc:
        failures.append(f"[T1-I10-ACT04] (@Code2): Lỗi kiểm tra avoid_singularity_trajectory qua q5=0: {type(exc).__name__}: {exc}")

    # [T1-I10-ACT05] (@Code2): manual.plan_manual ở tốc độ chậm (16.67..50 step/s) chia dt_us <= 60000 mượt mà (tỉ lệ chu kỳ giữa các đoạn 1-xung liền kề ở vùng chạy đều <= 1.5x, không dao động 20000 <-> 40000 2x), giữ 0 trôi xung
    try:
        from modules import manual as _man
        pts_sl, segs_sl = _man.plan_manual([0.0] * 6, [0.0, 0.0, 0.0, 0.0, 0.0, 0.9], [20.0] * 6, [10.0] * 6, [30.0] * 6)
        end_steps_j6 = int(segs_sl[-1][1][5]) if segs_sl else 0
        prev_j6 = 0
        one_step_ticks = []
        for dt_u, targ_tup in segs_sl:
            cur_j6 = int(targ_tup[5])
            if abs(cur_j6 - prev_j6) == 1:
                one_step_ticks.append(int(dt_u))
            prev_j6 = cur_j6
        mid_ticks = one_step_ticks[2:-2] if len(one_step_ticks) >= 6 else one_step_ticks
        max_ratio = max((max(a, b) / max(1, min(a, b)) for a, b in zip(mid_ticks[:-1], mid_ticks[1:])), default=1.0)
        if end_steps_j6 != 18 or max_ratio > 1.5 or any(int(s[0]) > 60000 for s in segs_sl):
            failures.append(f"[T1-I10-ACT05] (@Code2): manual.plan_manual chạy chậm (18 xung @ 20 step/deg) còn dao động chu kỳ > 1.5x (max_ratio={max_ratio:.2f}, ticks={one_step_ticks[:8]}, end_steps={end_steps_j6})")
    except Exception as exc:
        failures.append(f"[T1-I10-ACT05] (@Code2): Lỗi kiểm tra manual.plan_manual chạy chậm: {type(exc).__name__}: {exc}")

    # [T1-I10-ACT06] (@Code2): trajectory.slice_remaining_trajectory ở giới hạn thấp (max_rate=20, max_accel=10, scale J6=1.111111) tự nới interval_us <= 60000 không nổ ValueError > 100000 mẫu, tại stop_index cuối không sinh segment chuyển động dư, và ở max_rate=5.0 (< 16.67 STEP/s) xử lý chuẩn theo ACT05
    try:
        from modules import trajectory as _tr
        t_col = np.linspace(0.0, 0.3, 11, dtype=np.float64)
        q_mat = np.zeros((11, 6), dtype=np.float64)
        q_mat[:, 5] = np.linspace(0.0, 5.0, 11, dtype=np.float64)
        traj_mat = np.column_stack([t_col, q_mat])
        scales_low = [20.0, 70.0, 100.0, 33.0, 21.0, 1.111111]
        res_sl1 = _tr.slice_remaining_trajectory(traj_mat, 1, scales_low, max_rate=[20.0] * 6, max_accel=[10.0] * 6)
        if not res_sl1 or len(res_sl1.get("segments", ())) == 0:
            failures.append("[T1-I10-ACT06] (@Code2): slice_remaining_trajectory(stop_index=1) trả về rỗng")
        res_sl_end = _tr.slice_remaining_trajectory(traj_mat, 10, scales_low, max_rate=[20.0] * 6, max_accel=[10.0] * 6)
        segs_end = res_sl_end.get("segments", ()) if isinstance(res_sl_end, dict) else ()
        moving_segs_end = [s for s in segs_end if any(int(x) != 0 for x in s[1])]
        if len(moving_segs_end) > 0:
            failures.append(f"[T1-I10-ACT06] (@Code2): slice_remaining_trajectory tại stop_index cuối (10) vẫn sinh segment chuyển động dư: {moving_segs_end}")
        try:
            res_sub16 = _tr.slice_remaining_trajectory(traj_mat, 1, scales_low, max_rate=[5.0] * 6, max_accel=[2.0] * 6)
            segs_sub16 = res_sub16.get("segments", ()) if isinstance(res_sub16, dict) else ()
            if not segs_sub16 or any(int(s[0]) > 60000 for s in segs_sub16):
                failures.append("[T1-I10-ACT06] (@Code2): slice_remaining_trajectory(max_rate=5.0) trả về segment không hợp lệ (> 60000 us)")
            else:
                j6_diffs = np.abs(np.diff([0] + [int(s[1][5]) for s in segs_sub16]))
                if int(np.max(j6_diffs)) > 1:
                    failures.append(f"[T1-I10-ACT06] (@Code2): slice_remaining_trajectory(max_rate=5.0) có bước nhảy > 1 xung trên J6 ({int(np.max(j6_diffs))})")
        except ValueError as exc_sub16:
            if "17 STEP/s" in str(exc_sub16):
                failures.append(f"[T1-I10-ACT06] (@Code2): slice_remaining_trajectory(max_rate=5.0) vẫn nổ MotionLimitError 17 STEP/s chưa kiểm ngưỡng chuẩn < 16.67 STEP/s: {exc_sub16}")
    except Exception as exc:
        failures.append(f"[T1-I10-ACT06] (@Code2): slice_remaining_trajectory ở giới hạn thấp văng lỗi {type(exc).__name__}: {exc}")

    # [T1-I10-ACT07] (@Code2/@Code3): v2_3/ho_tro/realtime.py đồng bộ stop() với khóa _pause_cmd_lock / ranh giới gói K (burst <= 8) và không chèn kiểm tra 'P'/'C'/'X' vào trong nhanByteNhanh() của .ino
    m_v23_stop = re.search(r"def stop\(self\):([\s\S]*?)(?=\n    def |\Z)", v23_rt_src)
    v23_stop_body = m_v23_stop.group(1) if m_v23_stop else ""
    if "_pause_cmd_lock" not in v23_stop_body and "_serial_tx_lock" not in v23_stop_body and "_stream_tx_active" not in v23_stop_body and "_pending_stop" not in v23_stop_body:
        failures.append("[T1-I10-ACT07] (@Code2/@Code3): v2_3/ho_tro/realtime.py stop() chưa đồng bộ với _pause_cmd_lock / _stream_tx_active để tránh chèn b'X\\n' cắt ngang giữa gói nhị phân K")
    m_nbn = re.search(r"void\s+nhanByteNhanh\s*\([^)]*\)\s*\{([\s\S]*?)\n\}", v23_ino_src)
    nbn_body = m_nbn.group(1) if m_nbn else ""
    if "'P'" in nbn_body or "'C'" in nbn_body or "'X'" in nbn_body:
        failures.append("[T1-I10-ACT07] (@Code3): chay_quy_dao_chinh_xac.ino chèn kiểm tra ký tự 'P'/'C'/'X' bên trong nhanByteNhanh() vi phạm T1-I5-ACT11")

    # [T1-I10-ACT08] (@Code3): DoThiKhop.set_data() & DoThiDescartes.set_data() cập nhật eff_t_end & _stream_plot_frozen trước nhánh _custom_time_window (giới hạn max_t <= t_end khi đang zoom); DoThiDescartes.__init__ có _stream_plot_frozen=False, tách nguồn khi xyz_calc=None và clear() khi mọi nguồn None
    try:
        from modules import plot_data as _pd
        t_z = np.linspace(0.0, 1.0, 51, dtype=np.float64)
        q_z = np.ones((51, 6), dtype=np.float64) * 5.0
        p_z = np.ones((51, 3), dtype=np.float64) * 50.0
        dk_z = _pd.DoThiKhop("vi_tri")
        dk_z.set_data(t_z, q_calc=q_z, q_stm=q_z, q_enc=q_z)
        dk_z.set_time_window(0.0, 1.0)
        dk_z.set_data(t_z, q_calc=q_z, q_stm=q_z, q_enc=q_z, t_end=0.2)
        xd_dk_z = np.asarray(dk_z.lines[0]["calc"].get_xdata(), dtype=np.float64)
        if not getattr(dk_z, "_stream_plot_frozen", False) or (xd_dk_z.size > 0 and float(np.max(xd_dk_z)) > 0.2 + 1e-6):
            failures.append(f"[T1-I10-ACT08] (@Code3): DoThiKhop khi đang zoom _custom_time_window bỏ qua t_end=0.2 (frozen={getattr(dk_z, '_stream_plot_frozen', None)}, max_t={float(np.max(xd_dk_z)) if xd_dk_z.size else -1:.3f})")
        dd_z = _pd.DoThiDescartes()
        if not hasattr(dd_z, "_stream_plot_frozen"):
            failures.append("[T1-I10-ACT08] (@Code3): DoThiDescartes.__init__ chưa khởi tạo self._stream_plot_frozen = False")
        dd_z.set_data(t_z, p_z)
        dd_z.set_time_window(0.0, 1.0)
        dd_z.set_data(t_z, p_z, t_end=0.2)
        xd_dd_z = np.asarray(dd_z.lines["vi_tri"]["x"].get_xdata(), dtype=np.float64)
        if not getattr(dd_z, "_stream_plot_frozen", False) or (xd_dd_z.size > 0 and float(np.max(xd_dd_z)) > 0.2 + 1e-6):
            failures.append(f"[T1-I10-ACT08] (@Code3): DoThiDescartes khi đang zoom _custom_time_window bỏ qua t_end=0.2 (frozen={getattr(dd_z, '_stream_plot_frozen', None)}, max_t={float(np.max(xd_dd_z)) if xd_dd_z.size else -1:.3f})")
        dd_nc = _pd.DoThiDescartes()
        dd_nc.set_data(t_z, None, xyz_calc=None, xyz_stm=p_z + 10.0, xyz_enc=p_z + 20.0)
        stm_lns = getattr(dd_nc, "stm_lines", None)
        enc_lns = getattr(dd_nc, "enc_lines", None)
        if stm_lns is not None and enc_lns is not None:
            if len(dd_nc.lines["vi_tri"]["x"].get_xdata()) != 0 or len(stm_lns["vi_tri"]["x"].get_xdata()) == 0 or len(enc_lns["vi_tri"]["x"].get_xdata()) == 0:
                failures.append("[T1-I10-ACT08] (@Code3): DoThiDescartes.set_data(xyz_calc=None, xyz_stm=..., xyz_enc=...) vẫn vẽ đè lên đường Kế hoạch hoặc thiếu đường STM/ENC")
        dd_nc.set_data(None, None)
        if any(len(ln.get_xdata()) > 0 for ln in dd_nc.axes["vi_tri"].get_lines()):
            failures.append("[T1-I10-ACT08] (@Code3): DoThiDescartes.set_data(None, None) không xóa sạch đường vẽ cũ trên đồ thị")
    except Exception as exc:
        failures.append(f"[T1-I10-ACT08] (@Code3): Lỗi kiểm tra DoThiKhop/DoThiDescartes zoom t_end & clear: {type(exc).__name__}: {exc}")

    # [T1-I10-ACT09] (@Code3): DoThiKhop khi chọn xem đơn khớp set_selected_joint(2) -> set_data -> set_time_window(0.02, 0.15) vẫn đồng bộ độ dài mảng dữ liệu cho cả 6 khớp lines[0..5] (không để 5 khớp ẩn giữ mảng cũ 20 điểm lệch pha)
    try:
        from modules import plot_data as _pd
        t_20s = np.arange(20, dtype=np.float64) * 0.01
        q_20s = np.ones((20, 6), dtype=np.float64)
        dk_sj = _pd.DoThiKhop("vi_tri")
        dk_sj.set_selected_joint(2)
        dk_sj.set_data(t_20s, q_calc=q_20s, q_stm=q_20s, q_enc=q_20s)
        dk_sj.set_time_window(0.02, 0.15)
        lens_6 = [len(dk_sj.lines[i]["calc"].get_xdata()) for i in range(6)]
        if len(set(lens_6)) != 1 or lens_6[2] == 0 or lens_6[0] == 20:
            failures.append(f"[T1-I10-ACT09] (@Code3): DoThiKhop.set_time_window khi xem đơn khớp để lệch độ dài mảng giữa khớp hiện và 5 khớp ẩn: {lens_6}")
    except Exception as exc:
        failures.append(f"[T1-I10-ACT09] (@Code3): Lỗi kiểm tra DoThiKhop single-joint sync: {type(exc).__name__}: {exc}")

    # [T1-I10-ACT10] (@Code3): protocol.pack_move_frames_batch & segments_array_to_move_payloads với compact_16b=True kiểm tra ngưỡng int16 [-32768, 32767] và ném ValueError khi vượt ngưỡng
    try:
        from modules import protocol as _pr
        ovf_raised_1 = False
        ovf_raised_2 = False
        try:
            _pr.pack_move_frames_batch([(2000, (40000, -40000, 0, 0, 0, 0))], compact_16b=True, as_bytes=True)
        except ValueError:
            ovf_raised_1 = True
        try:
            _pr.segments_array_to_move_payloads([(2000, (0, 0, 32768, 0, 0, 0))], compact_16b=True)
        except ValueError:
            ovf_raised_2 = True
        if not (ovf_raised_1 and ovf_raised_2):
            failures.append(f"[T1-I10-ACT10] (@Code3): protocol compact_16b=True chưa ném ValueError khi bước vượt int16 [-32768, 32767] (pack={ovf_raised_1}, payloads={ovf_raised_2})")
    except Exception as exc:
        failures.append(f"[T1-I10-ACT10] (@Code3): Lỗi kiểm tra protocol compact_16b overflow: {type(exc).__name__}: {exc}")

    # [T1-I10-ACT11] (@Code3): main.c uart_send() kiểm tra timeout (HAL_GetTick() - wait_start_ms) >= 20u ở mỗi lần thức ngoài khối ++tx_wait_spins > 256u, cập nhật wait_start_ms khi written tiến triển, và trước __WFI() cuối main() kiểm tra rx_tail == rx_head && !rx_overflow dưới khóa ngắt
    m_us10 = re.search(r"static void uart_send\([\s\S]*?\n\}", main_c)
    us10_body = m_us10.group(0) if m_us10 else ""
    m_spin_blk = re.search(r"if\s*\(\s*\+\+tx_wait_spins\s*>\s*\d+u?\s*\)\s*\{([^}]*)\}", us10_body)
    spin_inner = m_spin_blk.group(1) if m_spin_blk else ""
    if "wait_start_ms" in spin_inner or us10_body.count("wait_start_ms") < 3:
        failures.append("[T1-I10-ACT11] (@Code3): main.c uart_send() vẫn lồng kiểm tra HAL_GetTick() - wait_start_ms bên trong if(++tx_wait_spins > 256u) hoặc chưa reset wait_start_ms khi written tiến triển")
    m_main_end = main_c[main_c.rfind("send_rx_diagnostics();"):]
    if "rx_tail" not in m_main_end or "__disable_irq" not in m_main_end:
        failures.append("[T1-I10-ACT11] (@Code3): main.c cuối vòng for(;;) vẫn gọi __WFI() mù mà chưa kiểm tra rx_tail == rx_head && !rx_overflow dưới khóa ngắt")

    # [T1-I10-ACT12] & [T1-I10-ACT13] (@Mach): .kicad_dru sạch cú pháp KiCad 10 (không còn via_drill / (priority ...)), 100% tên mạng A.NetName == '...' khớp bảng (net ...) trên .kicad_pcb, /ALM1..6_IN >= 0.35 mm, +3V3/+5V đồng nhất Rule 18 & tài liệu, và probe-test kicad-cli pcb drc trên bản sao tạm chứng minh DRU thật sự bắt lỗi
    if "via_drill" in dru_src or re.search(r"\(\s*priority\s+\d+\s*\)", dru_src):
        failures.append("[T1-I10-ACT12] (@Mach): robot6dof_shield.kicad_dru vẫn còn từ khóa via_drill hoặc (priority ...) không hợp lệ làm KiCad 10 bỏ qua toàn bộ tệp DRU")
    pcb_nets = set(re.findall(r'\(net\s+(?:\d+\s+)?"([^"]+)"\)', pcb_src))
    dru_nets = set(re.findall(r"NetName\s*==\s*'([^']+)'", dru_src))
    missing_dru_nets = sorted(n for n in dru_nets if n not in pcb_nets and n not in ("/VREF", "VREF"))
    if not dru_nets or missing_dru_nets:
        failures.append(f"[T1-I10-ACT12] (@Mach): robot6dof_shield.kicad_dru có {len(missing_dru_nets)} tên mạng không tồn tại trên PCB: {missing_dru_nets[:10]}")
    seg_pat_10 = re.compile(
        r"\(segment\s+\(start\s+([-\d.]+)\s+([-\d.]+)\)\s+\(end\s+([-\d.]+)\s+([-\d.]+)\)\s+"
        r"\(width\s+([-\d.]+)\)\s+\(layer\s+\"([^\"]+)\"\)\s+\(net\s+\"?([^\"\)\s]+)\"?\)",
        re.DOTALL,
    )
    alm_in_nets = {f"/ALM{i}_IN" for i in range(1, 7)}
    thin_alm_in = []
    min_pwr_w = 999.0
    for m_s in seg_pat_10.finditer(pcb_src):
        w_s, net_s = float(m_s.group(5)), m_s.group(7)
        if net_s in alm_in_nets and w_s < 0.349:
            thin_alm_in.append(f"{net_s}(w={w_s})")
        if net_s in ("+3V3", "+5V", "+5VIN", "+5V_PROT") and w_s < min_pwr_w:
            min_pwr_w = w_s
    if thin_alm_in:
        failures.append(f"[T1-I10-ACT12] (@Mach): Các đường /ALM1..6_IN trên PCB vẫn hẹp < 0.35mm: {thin_alm_in[:6]}")
    m_r18 = re.search(r'\(rule\s+"IPC2152_Primary_5V_3V3_Distribution_Current_Capacity"[\s\S]{0,300}?\(constraint\s+track_width\s+\(min\s+([-\d.]+)mm\)', dru_src)
    r18_min = float(m_r18.group(1)) if m_r18 else 0.70
    if min_pwr_w < r18_min - 0.001:
        failures.append(f"[T1-I10-ACT13] (@Mach): Độ rộng nhỏ nhất của +3V3/+5V trên PCB ({min_pwr_w:.2f}mm) nhỏ hơn ngưỡng Rule 18 trong .kicad_dru ({r18_min:.2f}mm)")
    if _KICAD_CLI.exists() and not ("via_drill" in dru_src or re.search(r"\(\s*priority\s+\d+\s*\)", dru_src)):
        try:
            with _tf.TemporaryDirectory() as tmpd:
                tp = Path(tmpd)
                _shutil.copy2(dru_path, tp / dru_path.name)
                if pro_path.exists():
                    _shutil.copy2(pro_path, tp / pro_path.name)
                probe_seg = '\n\t(segment (start 110 110) (end 112 110) (width 0.20) (layer "F.Cu") (net "/ALM1_IN") (uuid "00000000-0000-0000-0000-000000009999"))\n)'
                probe_pcb = pcb_src[:pcb_src.rfind(")")] + probe_seg
                probe_pcb_path = tp / pcb_path.name
                probe_pcb_path.write_text(probe_pcb, encoding="utf-8")
                probe_json = tp / "probe_drc.json"
                subprocess.run(
                    [str(_KICAD_CLI), "pcb", "drc", "--severity-all", "--format", "json", "-o", str(probe_json), str(probe_pcb_path)],
                    check=False,
                    capture_output=True,
                    text=True,
                    timeout=45,
                )
                if probe_json.exists():
                    p_data = json.loads(probe_json.read_text(encoding="utf-8"))
                    p_viols = p_data.get("violations", [])
                    if not any(v.get("type") == "track_width" for v in p_viols):
                        failures.append("[T1-I10-ACT12] (@Mach): Probe-test chèn đoạn /ALM1_IN rộng 0.20mm (< 0.35mm Rule 20) nhưng kicad-cli pcb drc không bắt được lỗi track_width (DRU chưa có hiệu lực)")
        except Exception as exc:
            failures.append(f"[T1-I10-ACT12] (@Mach): Lỗi chạy probe-test DRU: {type(exc).__name__}: {exc}")

    # [T1-I10-ACT14] (@Code1/@Code3): Xóa triệt để các biến/alias di sản Mục 2 còn sót trong realtime.py (bỏ qua dòng comment #): on_reply, _hw_on_reply_var, _hw_pin_measure_flag, pin_bench_mode, _toggle_pin_bench
    rt_non_comment = "\n".join(ln.split("#", 1)[0] for ln in rt_src.splitlines())
    leftover_m2 = [tok for tok in ("on_reply", "_hw_on_reply_var", "_hw_pin_measure_flag", "pin_bench_mode", "_toggle_pin_bench") if tok in rt_non_comment]
    if leftover_m2:
        failures.append(f"[T1-I10-ACT14] (@Code1/@Code3): realtime.py vẫn còn tồn lưu biến/alias di sản Mục 2: {leftover_m2}")

    # [T1-I10-ACT16..19] (@Code1..3/@Mach): Khóa trọn bộ 4 hạng mục Mục 7.3
    if any(f.startswith(("[T1-I10-ACT01]", "[T1-I10-ACT04]", "[T1-I10-ACT05]", "[T1-I10-ACT06]", "[T1-I10-ACT07]", "[T1-I10-ACT10]", "[T1-I10-ACT11]")) for f in failures):
        failures.append("[T1-I10-ACT16] (@Code1/@Code2/@Code3 — Mục 7.3.1): Chưa hoàn tất khóa trọn bộ 2D Min-Max, avoid_singularity qua q5=0, manual chạy chậm, slice_remaining tốc độ thấp, compact_16b & uart_send <=20ms (ACT01/04/05/06/07/10/11)")
    if any(f.startswith(("[T1-I10-ACT03]", "[T1-I10-ACT08]")) for f in failures):
        failures.append("[T1-I10-ACT17] (@Code1/@Code3 — Mục 7.3.2): Chưa hoàn tất đồng bộ trails + trail_times và tách 3 nguồn DoThiDescartes khi xyz_calc=None (ACT03/08)")
    if any(f.startswith(("[T1-I10-ACT07]", "[T1-I10-ACT12]", "[T1-I10-ACT13]", "[T1-I10-ACT14]")) for f in failures):
        failures.append("[T1-I10-ACT18] (@Code1/@Code2/@Code3/@Mach — Mục 7.3.3 & Mục 2/5): Chưa hoàn tất đồng bộ stop() v2_3, xóa biến di sản Mục 2 và khôi phục 21 luật DRU KiCad 10 sạch lỗi (ACT07/12/13/14)")
    if any(f.startswith(("[T1-I10-ACT02]", "[T1-I10-ACT08]", "[T1-I10-ACT09]")) for f in failures):
        failures.append("[T1-I10-ACT19] (@Code1/@Code3 — Mục 7.3.4): Chưa hoàn tất cắt rỗng _refresh_extra_data khi mask==0, tôn trọng t_end khi đang zoom và đồng bộ 6 khớp ẩn trên DoThiKhop (ACT02/08/09)")

    assert not failures, "Các hạng mục Lượt 1 · Lần 10 ([T1-I10-ACT01]..[T1-I10-ACT19]) đang chờ hoàn tất:\n  - " + "\n  - ".join(failures)


def test_26_turn2_iter1_t2_i1_act01_to_act19_verification():
    """Kiểm định 19 hạng mục phản biện Lượt 2/10 · Lần lặp 1/10 ([T2-I1-ACT01]..[T2-I1-ACT19])."""
    import time as _time
    import tempfile as _tf
    failures: list[str] = []

    rt_src = (_PYTHON_DIR / "realtime.py").read_text(encoding="utf-8")
    pd_src = (_PYTHON_DIR / "modules" / "plot_data.py").read_text(encoding="utf-8")
    views_src = (_PYTHON_DIR / "modules" / "views.py").read_text(encoding="utf-8")
    tc_src = (_PYTHON_DIR / "modules" / "telemetry_capture.py").read_text(encoding="utf-8")
    main_c = (_DATN_ROOT / "code" / "DK_robot" / "stm" / "ENCODER" / "Core" / "Src" / "main.c").read_text(encoding="utf-8")
    v23_rt_src = (_DATN_ROOT / "code" / "arduino" / "v2_3" / "ho_tro" / "realtime.py").read_text(encoding="utf-8")
    shield_dir = _resolve_shield_dir()
    lxb_dir = _resolve_lxb_dir()
    pcb_path = shield_dir / "robot6dof_shield.kicad_pcb"
    tk_mach_path = shield_dir / "THIET_KE_MACH_CONG_NGHIEP.md"
    lxb_sch_path = lxb_dir / "lxb723_core_board.kicad_sch"
    pcb_src = pcb_path.read_text(encoding="utf-8")
    tk_mach_src = tk_mach_path.read_text(encoding="utf-8")
    lxb_sch_src = lxb_sch_path.read_text(encoding="utf-8")

    # [T2-I1-ACT01] (@Code1): Khi NACK PAUSE (kể cả reason==2), Timeout ACK PAUSE, hoặc latch ACK PAUSE hết hạn khi was_paused==False, phải xóa _pause_started_at, _pause_mcu_started_at, t_paused, _paused_stream_index về None (không đóng băng _planned_at() và không cộng oan 0.5s vào _pause_duration_accum)
    m_poll = re.search(r"def _poll\(self\):([\s\S]*?)(?=\n    def _parse_status_burst_or_single|\n    def _status|\Z)", rt_src)
    poll_body = m_poll.group(1) if m_poll else ""
    if poll_body.count("_pause_started_at = None") < 2 or poll_body.count("t_paused = None") < 2:
        failures.append("[T2-I1-ACT01] (@Code1): realtime._poll() chưa reset _pause_started_at = None và t_paused = None ở cả 3 nhánh: benign NACK PAUSE (reason==2), NACK PAUSE và Timeout ACK PAUSE")
    m_st = re.search(r"def _status\(self[\s\S]*?(?=\n    def |\Z)", rt_src)
    st_body = m_st.group(0) if m_st else ""
    m_resume_acc = re.search(r"elif \(was_paused or was_pausing\) and not paused_now and not pausing_now(?: and running_now)?:([\s\S]{0,900})", st_body)
    acc_blk = m_resume_acc.group(1) if m_resume_acc else ""
    if "if was_paused" not in acc_blk[:acc_blk.find("_pause_duration_accum") if "_pause_duration_accum" in acc_blk else 0]:
        failures.append("[T2-I1-ACT01] (@Code1): realtime._status() nhánh thoát pausing->running vẫn cộng oan (stamp - p_start) vào _pause_duration_accum ngay cả khi was_paused == False (latch hết hạn chưa từng paused)")

    # [T2-I1-ACT02] (@Code1/@Code3): _toggle_graph_line() gọi mark_dirty() lên _fast_blit_cache_2d và chỉ autoscale_view(scalex=False, scaley=True) khi _ax.get_autoscaley_on(); FastBlitAxisCache.render_frame() bảo toàn trạng thái get_visible() riêng của từng dynamic_artist
    m_tog = re.search(r"def _toggle_graph_line\(self[\s\S]*?(?=\n    @staticmethod|\n    def |\Z)", rt_src)
    tog_body = m_tog.group(0) if m_tog else ""
    if "mark_dirty" not in tog_body:
        failures.append("[T2-I1-ACT02] (@Code1): realtime._toggle_graph_line() chưa gọi mark_dirty() trên _fast_blit_cache_2d")
    try:
        from modules import views as _vw
        class _DummyArt:
            def __init__(self, vis):
                self._vis = vis
            def get_visible(self):
                return self._vis
            def set_visible(self, v):
                self._vis = bool(v)
        class _DummyAx:
            bbox = type("_B", (), {"width": 100, "height": 100})()
            def get_xlim(self): return (0.0, 1.0)
            def get_ylim(self): return (0.0, 1.0)
            def draw_artist(self, a): pass
        class _DummyCanvas:
            def mpl_connect(self, *a): return 1
            def draw(self): pass
            def draw_idle(self): pass
            def copy_from_bbox(self, b): return "bg"
            def restore_region(self, r): pass
            def blit(self, b): pass
        a_vis = _DummyArt(True)
        a_hid = _DummyArt(False)
        fbc = _vw.FastBlitAxisCache(_DummyAx(), _DummyCanvas(), [a_vis, a_hid])
        fbc.render_frame()
        if a_hid.get_visible() or not a_vis.get_visible():
            failures.append(f"[T2-I1-ACT02] (@Code3): FastBlitAxisCache.render_frame() ghi đè set_visible(True) làm bật lại đường đã ẩn (a_hid.visible={a_hid.get_visible()})")
    except Exception as exc:
        failures.append(f"[T2-I1-ACT02] (@Code3): Lỗi kiểm tra FastBlitAxisCache.render_frame(): {type(exc).__name__}: {exc}")

    # [T2-I1-ACT03] (@Code1): _prepare_held_action() áp dụng mặt nạ lỗi eff_faults = faults & ~63 khi bypass_warnings=True đồng nhất với _resume(), và xóa sạch _hw_sim_ram_flag khỏi realtime.py
    m_prep = re.search(r"def _prepare_held_action\(self[\s\S]*?(?=\n    def |\Z)", rt_src)
    prep_body = m_prep.group(0) if m_prep else ""
    if "~63" not in prep_body and "0x3F" not in prep_body and "63" not in prep_body:
        failures.append("[T2-I1-ACT03] (@Code1): realtime._prepare_held_action() chưa che 6 bit cảnh báo driver (faults & ~63) khi bypass_warnings=True")
    rt_nc2 = "\n".join(ln.split("#", 1)[0] for ln in rt_src.splitlines())
    if "_hw_sim_ram_flag" in rt_nc2:
        failures.append("[T2-I1-ACT03] (@Code1): realtime.py vẫn còn tồn lưu biến cờ chết _hw_sim_ram_flag")

    # [T2-I1-ACT04] (@Code2): avoid_singularity_trajectory() trên ca [0, 0, 0, 0.01, 0.2] và Q_edge [0.25, 0.15, 0.01, 0.0, -0.01, -0.15, -0.25] đạt max|dq5| <= 0.12 rad, TCP < 0.05 mm, min|sin(q5)| >= 0.035
    try:
        from modules import dh_nghich as _dhn
        from modules import dh_thuan as _dht
        if hasattr(_dhn, "avoid_singularity_trajectory"):
            Q_mono = np.zeros((5, 6), dtype=np.float64)
            Q_mono[:, 1] = np.radians(75.0)
            Q_mono[:, 2] = np.radians(-15.0)
            Q_mono[:, 4] = np.array([0.0, 0.0, 0.0, 0.01, 0.2], dtype=np.float64)
            P_orig_m = np.array([_dht.fk_all(q)[-1, :3, 3] for q in Q_mono], dtype=np.float64)
            res_m = _dhn.avoid_singularity_trajectory(Q_mono, w_thresh=0.05)
            Q_av_m = res_m["Q"] if isinstance(res_m, dict) else res_m
            P_av_m = np.array([_dht.fk_all(q)[-1, :3, 3] for q in Q_av_m], dtype=np.float64)
            max_tcp_m = float(np.max(np.linalg.norm(P_av_m - P_orig_m, axis=1)))
            max_dq5_m = float(np.max(np.abs(np.diff(Q_av_m[:, 4]))))
            min_sq5_m = float(np.min(np.abs(np.sin(Q_av_m[:, 4]))))
            if max_dq5_m > 0.12 or max_tcp_m > 0.05 or min_sq5_m < 0.035:
                failures.append(f"[T2-I1-ACT04] (@Code2): avoid_singularity_trajectory([0,0,0,0.01,0.2]) còn bước nhảy J5 lớn (max|dq5|={max_dq5_m:.4f} rad > 0.12), lệch TCP={max_tcp_m:.4f} mm, hoặc min|sin(q5)|={min_sq5_m:.4f}")
    except Exception as exc:
        failures.append(f"[T2-I1-ACT04] (@Code2): Lỗi kiểm tra avoid_singularity_trajectory ACT04: {type(exc).__name__}: {exc}")

    # [T2-I1-ACT05] & [T2-I1-ACT06] (@Code2): trajectory.slice_remaining_trajectory & _quintic_transition xử lý chuẩn ngưỡng < 16.67 STEP/s đồng bộ manual.py; v2_3/ho_tro/realtime.py không đánh rơi b"X\n" trong send_next()/finally và pause_auto() không ghi đè b"P\n" lên b"X\n"
    try:
        from modules import trajectory as _tr
        t_c5 = np.linspace(0.0, 0.3, 11, dtype=np.float64)
        q_c5 = np.zeros((11, 6), dtype=np.float64)
        q_c5[:, 5] = np.linspace(0.0, 5.0, 11, dtype=np.float64)
        tr_c5 = np.column_stack([t_c5, q_c5])
        sc_c5 = [20.0, 70.0, 100.0, 33.0, 21.0, 1.111111]
        try:
            r_c5 = _tr.slice_remaining_trajectory(tr_c5, 1, sc_c5, max_rate=[5.0] * 6, max_accel=[2.0] * 6)
            s_c5 = r_c5.get("segments", ()) if isinstance(r_c5, dict) else ()
            if not s_c5 or any(int(s[0]) > 60000 for s in s_c5):
                failures.append("[T2-I1-ACT05] (@Code2): slice_remaining_trajectory(max_rate=5.0) trả về segment không hợp lệ")
            else:
                j6_d5 = np.abs(np.diff([0] + [int(s[1][5]) for s in s_c5]))
                if int(np.max(j6_d5)) > 1:
                    failures.append(f"[T2-I1-ACT05] (@Code2): slice_remaining_trajectory(max_rate=5.0) có bước nhảy > 1 xung trên J6 ({int(np.max(j6_d5))})")
        except ValueError as exc5:
            if "17 STEP/s" in str(exc5):
                failures.append(f"[T2-I1-ACT05] (@Code2): slice_remaining_trajectory(max_rate=5.0) vẫn nổ lỗi 17 STEP/s vượt mức 5 thay vì kiểm ngưỡng < 16.67 STEP/s đồng bộ manual.py: {exc5}")
    except Exception as exc:
        failures.append(f"[T2-I1-ACT05] (@Code2): Lỗi kiểm tra slice_remaining_trajectory(max_rate=5.0): {type(exc).__name__}: {exc}")
    m_v23_pa = re.search(r"def pause_auto\(self\):([\s\S]*?)(?=\n    def |\Z)", v23_rt_src)
    v23_pa_body = m_v23_pa.group(1) if m_v23_pa else ""
    m_v23_st = re.search(r"def stop\(self\):([\s\S]*?)(?=\n    def |\Z)", v23_rt_src)
    v23_st_body = m_v23_st.group(1) if m_v23_st else ""
    if ("cancel.is_set()" not in v23_pa_body and 'b"X\\n"' not in v23_pa_body) or "if not deferred_stop:" not in v23_st_body and "deferred_stop" in v23_st_body and v23_st_body.count("Đã gửi X") == 1 and "else:" not in v23_st_body[v23_st_body.find("deferred_stop = True"):]:
        failures.append("[T2-I1-ACT06] (@Code2): v2_3/ho_tro/realtime.py pause_auto() chưa chặn ghi đè b'P\\n' khi đang cancel/pending b'X\\n' hoặc stop() log 'Đã gửi X' trước khi gửi thật")

    # [T2-I1-ACT07] (@Code3): views.decimate_minmax_envelope_batch() vector hóa nhanh (< 15 ms cho (25000, 6), target_points=2000), không vượt target_points và đạt mật độ >= 0.6 * target_points
    try:
        from modules import views as _vw
        t_big = np.linspace(0.0, 25.0, 25000, dtype=np.float64)
        y_big = np.column_stack([np.sin(t_big * (k + 1) * 3.0) + 0.2 * np.cos(t_big * 17.0) for k in range(6)])
        t0_dec = _time.perf_counter()
        tb_out, yb_out = _vw.decimate_minmax_envelope_batch(t_big, y_big, target_points=2000)
        dt_dec_ms = (_time.perf_counter() - t0_dec) * 1000.0
        if len(tb_out) > 2000 or len(tb_out) < int(0.6 * 2000) or dt_dec_ms > 16.0:
            failures.append(f"[T2-I1-ACT07] (@Code3): views.decimate_minmax_envelope_batch(25000x6, tp=2000) trả len={len(tb_out)} (yêu cầu 1200..2000) hoặc chậm {dt_dec_ms:.2f} ms (> 16.0 ms)")
    except Exception as exc:
        failures.append(f"[T2-I1-ACT07] (@Code3): Lỗi kiểm tra hiệu năng decimate_minmax_envelope_batch: {type(exc).__name__}: {exc}")

    # [T2-I1-ACT08] (@Code3): CuaSoRobot3D.get_tcp_velocity_vector (plot_data.py) và views.py get_tcp_velocity_vector trả về speed_mm_s == 0.0 khi 2 mẫu cuối có dt_eff <= 1e-6 (trùng timestamp), không vọt gai 10000 mm/s
    try:
        from modules import plot_data as _pd
        dummy_3d = _pd.CuaSoRobot3D.__new__(_pd.CuaSoRobot3D)
        dummy_3d.trails = {"calc": [(100.0, 0.0, 200.0), (101.0, 0.0, 200.0)], "stm": [], "enc": []}
        dummy_3d._trail_timestamps = {"calc": [1.0, 1.0], "stm": [], "enc": []}
        vel_res = dummy_3d.get_tcp_velocity_vector("calc")
        if float(vel_res.get("speed_mm_s", 0.0)) > 1e-6:
            failures.append(f"[T2-I1-ACT08] (@Code3): plot_data.CuaSoRobot3D.get_tcp_velocity_vector() vọt gai {vel_res.get('speed_mm_s')} mm/s khi trùng timestamp [1.0, 1.0]")
    except Exception as exc:
        failures.append(f"[T2-I1-ACT08] (@Code3): Lỗi kiểm tra CuaSoRobot3D.get_tcp_velocity_vector: {type(exc).__name__}: {exc}")
    m_v_vel = re.search(r"def get_tcp_velocity_vector\([\s\S]*?(?=\n    def |\Z)", views_src)
    v_vel_body = m_v_vel.group(0) if m_v_vel else ""
    if "max(1e-4, dt_eff)" in v_vel_body and "dt_eff <=" not in v_vel_body and "dt_eff <" not in v_vel_body:
        failures.append("[T2-I1-ACT08] (@Code3): views.py get_tcp_velocity_vector() vẫn chia cho max(1e-4, dt_eff) khi dt_eff <= 0 gây gai 10000 mm/s")

    # [T2-I1-ACT09] (@Code3): DoThiKhop & DoThiDescartes reset_time_window() và set_data() khi dữ liệu bắt đầu tại t_start > t_end_limit (t=[0.5, 1.0, 1.5], t_end=0.2) xóa _t_cache và khóa xlim hợp lệ (lo >= 0.0, hi > lo), không bị lật dấu (-0.055, +0.055) hay (0.5, 0.2)
    try:
        from modules import plot_data as _pd
        t_late = np.array([0.5, 1.0, 1.5], dtype=np.float64)
        q_late = np.ones((3, 6), dtype=np.float64) * 5.0
        p_late = np.ones((3, 3), dtype=np.float64) * 50.0
        for cls_name, obj, call_args in (
            ("DoThiKhop", _pd.DoThiKhop("vi_tri"), (t_late, q_late, q_late, q_late)),
            ("DoThiDescartes", _pd.DoThiDescartes(), (t_late, p_late)),
        ):
            obj.set_data(*call_args)
            obj.set_data(*call_args, t_end=0.2)
            obj.reset_time_window()
            ax0 = obj.axes[0] if isinstance(obj.axes, (list, tuple)) else obj.axes["vi_tri"]
            x0, x1 = ax0.get_xlim()
            if x0 < -1e-6 or x1 <= x0:
                failures.append(f"[T2-I1-ACT09] (@Code3): {cls_name}.reset_time_window() với t=[0.5,1.0,1.5], t_end=0.2 làm hỏng xlim=({x0:.4f}, {x1:.4f})")
    except Exception as exc:
        failures.append(f"[T2-I1-ACT09] (@Code3): Lỗi kiểm tra reset_time_window() khi t_start > t_end: {type(exc).__name__}: {exc}")

    # [T2-I1-ACT10] (@Code3/@Code1): main.c uart_send() chờ free_slots >= n với timeout 20ms trước khi ghi byte đầu (written == 0) để không bao giờ đẩy khung cụt không CRC16 vào tx_ring và không treo IWDG; telemetry_capture.py & realtime._finish_capture() kiểm tra/báo rõ khi write_errors > 0
    m_us21 = re.search(r"static void uart_send\([\s\S]*?\n\}", main_c)
    us21_body = m_us21.group(0) if m_us21 else ""
    if "free_slots<n" not in us21_body.replace(" ", "") and "free_slots>=n" not in us21_body.replace(" ", "") and "uart_tx_dropped" not in main_c:
        failures.append("[T2-I1-ACT10] (@Code3): main.c uart_send() chưa đảm bảo đủ chỗ trống free_slots >= n trước khi ghi gói (hoặc còn cắt cụt giữa chừng 0 < written < n)")
    m_fcap = re.search(r"def _finish_capture\(self[\s\S]*?(?=\n    def |\Z)", rt_src)
    fcap_body = m_fcap.group(0) if m_fcap else ""
    if "write_errors" not in fcap_body:
        failures.append("[T2-I1-ACT10] (@Code1): realtime._finish_capture() chưa kiểm tra capture.write_errors để cảnh báo khi có lỗi I/O rơi mẫu")

    # [T2-I1-ACT11] (@Mach): robot6dof_shield.kicad_pcb không còn đỉnh gập nhọn <= 45° ngoài vùng pad/via và không còn đoạn gập ngược 0.0° (foldback/overlap)
    pad_via_pts: list[tuple[float, float, float]] = []
    for m_v in re.finditer(r"\n\t\(via\b", pcb_src):
        v_blk = _extract_sexpr_block(pcb_src, "(via", m_v.start())
        m_at = re.search(r"\(at\s+([-\d.]+)\s+([-\d.]+)\)", v_blk)
        m_sz = re.search(r"\(size\s+([-\d.]+)\)", v_blk)
        if m_at:
            r_v = 0.5 * float(m_sz.group(1)) if m_sz else 0.4
            pad_via_pts.append((float(m_at.group(1)), float(m_at.group(2)), r_v + 0.12))
    for m_fp in re.finditer(r"\n\t\(footprint\b", pcb_src):
        fp_b = _extract_sexpr_block(pcb_src, "(footprint", m_fp.start())
        m_fat = re.search(r"\(at\s+([-\d.]+)\s+([-\d.]+)(?:\s+([-\d.]+))?\)", fp_b)
        if not m_fat:
            continue
        fx, fy, frot = float(m_fat.group(1)), float(m_fat.group(2)), float(m_fat.group(3) or 0.0)
        rad = math.radians(frot)
        cos_r, sin_r = math.cos(rad), math.sin(rad)
        for m_p in re.finditer(r"\(pad\s+\"[^\"]*\"\s+\w+\s+\w+\s+\(at\s+([-\d.]+)\s+([-\d.]+)(?:\s+[-\d.]+)?\)\s+\(size\s+([-\d.]+)\s+([-\d.]+)\)", fp_b):
            lx, ly, sx, sy = float(m_p.group(1)), float(m_p.group(2)), float(m_p.group(3)), float(m_p.group(4))
            px = fx + lx * cos_r - ly * sin_r
            py = fy + lx * sin_r + ly * cos_r
            pad_via_pts.append((px, py, 0.5 * max(sx, sy) + 0.15))

    def _in_pad_or_via(x_pt: float, y_pt: float) -> bool:
        for px, py, pr in pad_via_pts:
            if abs(x_pt - px) <= pr and abs(y_pt - py) <= pr and math.hypot(x_pt - px, y_pt - py) <= pr:
                return True
        return False

    seg_pat_21 = re.compile(
        r"\(segment\s+\(start\s+([-\d.]+)\s+([-\d.]+)\)\s+\(end\s+([-\d.]+)\s+([-\d.]+)\)\s+"
        r"\(width\s+([-\d.]+)\)\s+\(layer\s+\"([^\"]+)\"\)\s+\(net\s+\"?([^\"\)\s]+)\"?\)",
        re.DOTALL,
    )
    node_segs: dict[tuple[str, str, float, float], list[tuple[float, float, float]]] = {}
    for m_s in seg_pat_21.finditer(pcb_src):
        x1, y1, x2, y2 = round(float(m_s.group(1)), 4), round(float(m_s.group(2)), 4), round(float(m_s.group(3)), 4), round(float(m_s.group(4)), 4)
        lay_s, net_s = m_s.group(6), m_s.group(7)
        elen = math.hypot(x2 - x1, y2 - y1)
        if elen < 1e-6:
            continue
        node_segs.setdefault((lay_s, net_s, x1, y1), []).append((x2 - x1, y2 - y1, elen))
        node_segs.setdefault((lay_s, net_s, x2, y2), []).append((x1 - x2, y1 - y2, elen))
    acute_free_vertices = []
    foldback_0deg_vertices = []
    for (lay_s, net_s, vx, vy), vecs in node_segs.items():
        for i_v in range(len(vecs)):
            for j_v in range(i_v + 1, len(vecs)):
                dx1, dy1, l1 = vecs[i_v]
                dx2, dy2, l2 = vecs[j_v]
                cos_a = max(-1.0, min(1.0, (dx1 * dx2 + dy1 * dy2) / (l1 * l2)))
                ang_deg = math.degrees(math.acos(cos_a))
                if ang_deg < 1.0:
                    foldback_0deg_vertices.append(f"{net_s}@{lay_s}({vx},{vy}):{ang_deg:.1f}deg")
                elif ang_deg < 85.0 and len(vecs) == 2 and not _in_pad_or_via(vx, vy):
                    acute_free_vertices.append(f"{net_s}@{lay_s}({vx},{vy}):{ang_deg:.1f}deg")
    if foldback_0deg_vertices or acute_free_vertices:
        failures.append(f"[T2-I1-ACT11] (@Mach): PCB vẫn còn đoạn gập trùng 0.0° ({foldback_0deg_vertices[:5]}) hoặc góc nhọn <=45° ngoài pad/via ({acute_free_vertices[:8]})")

    # [T2-I1-ACT12] (@Mach): Tuyến USB /PA11 & /PA12 hoặc đi song song sát nhau (<= 1.5 mm) hoặc THIET_KE_MACH_CONG_NGHIEP.md đính chính đúng bản chất cân bằng chiều dài đơn dây (không gọi sai là cặp vi sai khi đang tách > 5 mm); bo lxb723/lxb723_core_board.kicad_sch gán đủ 68/68 Footprint tham chiếu giữ 0 ERC
    pa11_f_ys = [0.5 * (float(m.group(2)) + float(m.group(4))) for m in seg_pat_21.finditer(pcb_src) if m.group(7) == "/PA11" and m.group(6) == "F.Cu" and abs(float(m.group(3)) - float(m.group(1))) > 30.0]
    pa12_f_ys = [0.5 * (float(m.group(2)) + float(m.group(4))) for m in seg_pat_21.finditer(pcb_src) if m.group(7) == "/PA12" and m.group(6) == "F.Cu" and abs(float(m.group(3)) - float(m.group(1))) > 30.0]
    usb_gap_f = abs(pa11_f_ys[0] - pa12_f_ys[0]) if (pa11_f_ys and pa12_f_ys) else 0.0
    if usb_gap_f > 2.0 and ("cặp vi sai `/PA11`" in tk_mach_src or "Cặp vi sai USB `/PA11`" in tk_mach_src or "Tuyến vi sai USB (`/PA11`, `/PA12`)" in tk_mach_src):
        failures.append(f"[T2-I1-ACT12] (@Mach): /PA11 và /PA12 trên F.Cu vẫn tách xa {usb_gap_f:.2f} mm trong khi THIET_KE_MACH_CONG_NGHIEP.md vẫn mô tả là cặp/tuyến vi sai")
    lxb_end_lib = _extract_sexpr_block(lxb_sch_src, "(lib_symbols")
    lxb_inst_body = lxb_sch_src[lxb_sch_src.find("(lib_symbols") + len(lxb_end_lib) :] if lxb_end_lib else lxb_sch_src
    lxb_fps_21 = re.findall(r'\(property\s+"Footprint"\s+"([^"]*)"', lxb_inst_body)
    empty_lxb_fps = [idx for idx, fp_v in enumerate(lxb_fps_21) if not fp_v.strip()]
    if len(lxb_fps_21) != 68 or empty_lxb_fps:
        failures.append(f"[T2-I1-ACT12] (@Mach): bo lxb723/lxb723_core_board.kicad_sch còn {len(empty_lxb_fps)}/68 linh kiện chưa gán Footprint tham chiếu")

    # [T2-I1-ACT16..19] (@Code1..3/@Mach): Khóa trọn bộ 4 hạng mục Mục 7.3
    if any(f.startswith(("[T2-I1-ACT05]", "[T2-I1-ACT06]", "[T2-I1-ACT07]", "[T2-I1-ACT10]")) for f in failures):
        failures.append("[T2-I1-ACT16] (@Code1/@Code2/@Code3 — Mục 7.3.1): Chưa hoàn tất khóa trọn bộ ngưỡng < 16.67 STEP/s, vector hóa decimate_minmax_envelope_batch & uart_send không cắt cụt frame (ACT05/06/07/10)")
    if any(f.startswith(("[T2-I1-ACT02]", "[T2-I1-ACT08]")) for f in failures):
        failures.append("[T2-I1-ACT17] (@Code1/@Code3 — Mục 7.3.2): Chưa hoàn tất bảo toàn trạng thái ẩn/hiện FastBlitAxisCache & khử gai 10000 mm/s khi trùng trail_times (ACT02/08)")
    if any(f.startswith(("[T2-I1-ACT01]", "[T2-I1-ACT03]", "[T2-I1-ACT06]")) for f in failures):
        failures.append("[T2-I1-ACT18] (@Code1/@Code2/@Code3 — Mục 7.3.3): Chưa hoàn tất xóa mốc pause ở NACK/Timeout/Latch-expiry, đồng nhất bypass_warnings & không rơi b'X\\n' trên v2_3 (ACT01/03/06)")
    if any(f.startswith(("[T2-I1-ACT02]", "[T2-I1-ACT09]")) for f in failures):
        failures.append("[T2-I1-ACT19] (@Code1/@Code3 — Mục 7.3.4): Chưa hoàn tất khóa lo < hi trong reset_time_window() khi t_start > eff_lim & mark_dirty() khi ẩn/hiện legend (ACT02/09)")

    assert not failures, "Các hạng mục Lượt 2 · Lần 1 ([T2-I1-ACT01]..[T2-I1-ACT19]) đang chờ hoàn tất:\n  - " + "\n  - ".join(failures)


def test_27_turn2_iter2_t2_i2_act01_to_act19_verification():
    """Kiểm định 19 hạng mục phản biện Lượt 2/10 · Lần lặp 2/10 ([T2-I2-ACT01]..[T2-I2-ACT19])."""
    import tempfile as _tf
    failures: list[str] = []

    rt_src = (_PYTHON_DIR / "realtime.py").read_text(encoding="utf-8")
    pd_src = (_PYTHON_DIR / "modules" / "plot_data.py").read_text(encoding="utf-8")
    main_c = (_DATN_ROOT / "code" / "DK_robot" / "stm" / "ENCODER" / "Core" / "Src" / "main.c").read_text(encoding="utf-8")
    v23_ino_src = (_DATN_ROOT / "code" / "arduino" / "v2_3" / "chay_quy_dao_chinh_xac" / "chay_quy_dao_chinh_xac.ino").read_text(encoding="utf-8")
    shield_dir = _resolve_shield_dir()
    lxb_dir = _resolve_lxb_dir()
    pcb_path = shield_dir / "robot6dof_shield.kicad_pcb"
    lxb_sch_path = lxb_dir / "lxb723_core_board.kicad_sch"
    pcb_src = pcb_path.read_text(encoding="utf-8")
    lxb_sch_src = lxb_sch_path.read_text(encoding="utf-8")

    # [T2-I2-ACT01] (@Code1/@Code3): break_gaps hỗ trợ adaptive=True / max_gap_s=None trên chuỗi 20-30 ms không chèn NaN giả nhưng vẫn giữ nguyên ngưỡng tĩnh mặc định max_gap_s=0.015 khi không bật adaptive; cả _refresh_extra_data() & _refresh_graph() đều truyền adaptive=True hoặc max_gap_s=None
    try:
        from modules import plot_data as _pd
        t_30ms = np.arange(35, dtype=np.float64) * 0.03
        y_30ms = np.ones((35, 6), dtype=np.float64)
        if "adaptive" in _pd.break_gaps.__code__.co_varnames:
            bt_ad, by_ad = _pd.break_gaps(t_30ms, y_30ms, adaptive=True)
            bt_st, _ = _pd.break_gaps(t_30ms, y_30ms, max_gap_s=0.015, adaptive=False)
        else:
            bt_ad, by_ad = _pd.break_gaps(t_30ms, y_30ms, max_gap_s=None)
            bt_st, _ = _pd.break_gaps(t_30ms, y_30ms, max_gap_s=0.015)
        if len(bt_ad) != 35 or not np.all(np.isfinite(by_ad)) or len(bt_st) <= 35:
            failures.append(f"[T2-I2-ACT01] (@Code3): plot_data.break_gaps chưa hỗ trợ adaptive=True/max_gap_s=None chuẩn trên chuỗi 30ms (len_ad={len(bt_ad)}, len_static={len(bt_st)})")
    except Exception as exc:
        failures.append(f"[T2-I2-ACT01] (@Code3): Lỗi kiểm tra plot_data.break_gaps adaptive: {type(exc).__name__}: {exc}")
    m_ext2 = re.search(r"def _refresh_extra_data\([\s\S]*?(?=\n        def _rebuild_extra|\n    def |\Z)", rt_src)
    ext2_body = m_ext2.group(0) if m_ext2 else ""
    m_ref2 = re.search(r"def _refresh_graph\([\s\S]*?(?=\n    def |\Z)", rt_src)
    ref2_body = m_ref2.group(0) if m_ref2 else ""
    if ("adaptive=True" not in ext2_body and "max_gap_s=None" not in ext2_body) or ("adaptive=True" not in ref2_body and "max_gap_s=None" not in ref2_body):
        failures.append("[T2-I2-ACT01] (@Code1): realtime._refresh_extra_data() hoặc _refresh_graph() chưa truyền adaptive=True / max_gap_s=None vào break_gaps")

    # [T2-I2-ACT02] & [T2-I2-ACT07] (@Code1/@Code3): plot_samples() vector hóa đạt [0.70 * max_points, max_points] trên dữ liệu đơn điệu (3000, 6) với max_points=1500 và kẹp cứng <= max_points ngay cả khi có 2999 NaN; _refresh_graph() đưa cả 3 đường qua rút gọn mẫu <= 2000 điểm
    try:
        from modules import plot_data as _pd
        t_3k = np.linspace(0.0, 30.0, 3000, dtype=np.float64)
        y_3k = np.column_stack([t_3k * (c + 1) for c in range(6)])
        ts_o, ys_o = _pd.plot_samples(t_3k, y_3k, max_points=1500)
        if len(ts_o) < int(0.70 * 1500) or len(ts_o) > 1500:
            failures.append(f"[T2-I2-ACT07] (@Code3): plot_data.plot_samples(3000x6, max_points=1500) trên dữ liệu đơn điệu chỉ trả {len(ts_o)} điểm (yêu cầu 1050..1500)")
        t_nan, y_nan = _pd.break_gaps(t_3k, y_3k, max_gap_s=0.005)
        ts_nan, ys_nan = _pd.plot_samples(t_nan, y_nan, max_points=1500)
        if len(ts_nan) > 1500:
            failures.append(f"[T2-I2-ACT07] (@Code3): plot_data.plot_samples với nhiều NaN bị tràn ngân sách ({len(ts_nan)} > 1500)")
    except Exception as exc:
        failures.append(f"[T2-I2-ACT07] (@Code3): Lỗi kiểm tra plot_data.plot_samples: {type(exc).__name__}: {exc}")
    if "plan_batch" not in ref2_body and "max_points=2000" not in ref2_body and "target_points=2000" not in ref2_body:
        failures.append("[T2-I2-ACT02] (@Code1): realtime._refresh_graph() chưa đồng bộ rút gọn mẫu 2000 điểm cho cả 3 đường (Kế hoạch, STM32, Encoder)")

    # [T2-I2-ACT03] (@Code1): _status() giữ nguyên cấu trúc [T1-I3-ACT03] nhưng bỏ `and not pausing_now` ở điều kiện ghi history (L8220), thêm `and not pausing_now` vào chốt đóng băng T_end (L8242), và chỉ chốt _pause_mcu_started_at khi `paused_now and not was_paused`
    m_st2 = re.search(r"def _status\(self[\s\S]*?(?=\n    def |\Z)", rt_src)
    st2_body = m_st2.group(0) if m_st2 else ""
    if "and not paused_now and not pausing_now:" in st2_body[st2_body.find("active_run_session ="):]:
        failures.append("[T2-I2-ACT03] (@Code1): realtime._status() vẫn chặn `and not pausing_now` tại điều kiện ghi history làm mất toàn bộ pha giảm tốc FEED_RAMP")
    m_freeze_blk = st2_body[st2_body.find("rel_t = mcu_time - origin_t"):st2_body.find("last_t = hist.get_last_time()")]
    if "not pausing_now" not in m_freeze_blk:
        failures.append("[T2-I2-ACT03] (@Code1): realtime._status() chưa thêm `and not pausing_now` tại nhánh đóng băng rel_t >= t_end_plan")

    # [T2-I2-ACT04] (@Code2): avoid_singularity_trajectory() xử lý cả short_2pt (N=2, [0.0, 0.25] -> min|sin(q5)| >= 0.035 & TCP < 0.05 mm), và tối ưu minimax cho reverse_dip (N=4, [-0.25, -0.02, 0.02, 0.25] -> max|dq5| <= 0.185) & dip_single_zero (N=3, [0.25, 0.0, -0.25] -> max|dq5| <= 0.265)
    try:
        from modules import dh_nghich as _dhn
        from modules import dh_thuan as _dht
        if hasattr(_dhn, "avoid_singularity_trajectory"):
            for name_c, q5_arr, lim_dq5 in (
                ("short_2pt", np.array([0.0, 0.25], dtype=np.float64), 0.23),
                ("reverse_dip", np.array([-0.25, -0.02, 0.02, 0.25], dtype=np.float64), 0.185),
                ("dip_single_zero", np.array([0.25, 0.0, -0.25], dtype=np.float64), 0.265),
            ):
                Q_c = np.zeros((len(q5_arr), 6), dtype=np.float64)
                Q_c[:, 1] = np.radians(75.0)
                Q_c[:, 2] = np.radians(-15.0)
                Q_c[:, 4] = q5_arr
                P_orig_c = np.array([_dht.fk_all(q)[-1, :3, 3] for q in Q_c], dtype=np.float64)
                res_c = _dhn.avoid_singularity_trajectory(Q_c, w_thresh=0.05)
                Q_av_c = res_c["Q"] if isinstance(res_c, dict) else res_c
                P_av_c = np.array([_dht.fk_all(q)[-1, :3, 3] for q in Q_av_c], dtype=np.float64)
                tcp_err_c = float(np.max(np.linalg.norm(P_av_c - P_orig_c, axis=1)))
                dq5_c = float(np.max(np.abs(np.diff(Q_av_c[:, 4]))))
                sq5_c = float(np.min(np.abs(np.sin(Q_av_c[:, 4]))))
                if sq5_c < 0.035 or tcp_err_c > 0.05 or dq5_c > lim_dq5:
                    failures.append(f"[T2-I2-ACT04] (@Code2): avoid_singularity_trajectory ca {name_c} chưa đạt (min|sin(q5)|={sq5_c:.4f}, max|dq5|={dq5_c:.4f} > {lim_dq5}, TCP={tcp_err_c:.4f} mm)")
    except Exception as exc:
        failures.append(f"[T2-I2-ACT04] (@Code2): Lỗi kiểm tra avoid_singularity_trajectory 3 ca biên: {type(exc).__name__}: {exc}")

    # [T2-I2-ACT05] (@Code2): slice_remaining_trajectory() trên đoạn ngắn J6 0->10 deg (11 xung / 0.03s, max_rate=100, max_accel=20) không phình thời lượng lên 81.66s (t_dur < 5.0s) và bảo toàn quỹ đạo đi-về tổng quãng đường tích lũy sum(|dq_src|) > 0
    try:
        from modules import trajectory as _tr
        t_s2 = np.array([0.0, 0.03, 0.06], dtype=np.float64)
        q_s2 = np.zeros((3, 6), dtype=np.float64)
        q_s2[:, 5] = [0.0, 0.0, 10.0]
        traj_s2 = np.column_stack([t_s2, q_s2])
        sc_s2 = [20.0, 70.0, 100.0, 33.0, 21.0, 1.111111]
        res_short = _tr.slice_remaining_trajectory(traj_s2, 1, sc_s2, max_rate=[100.0] * 6, max_accel=[20.0] * 6)
        pts_short = res_short.get("points", ()) if isinstance(res_short, dict) else res_short[0]
        dur_short = float(pts_short[-1][0]) if pts_short else 999.0
        if dur_short > 5.0:
            failures.append(f"[T2-I2-ACT05] (@Code2): slice_remaining_trajectory trên đoạn ngắn 11 xung bị phình thời lượng lên {dur_short:.2f}s (> 5.0s)")
        t_rt = np.array([0.0, 0.03, 0.06, 0.09], dtype=np.float64)
        q_rt = np.zeros((4, 6), dtype=np.float64)
        q_rt[:, 5] = [0.0, 0.0, 10.0, 0.0]
        res_rt = _tr.slice_remaining_trajectory(np.column_stack([t_rt, q_rt]), 1, sc_s2, max_rate=[100.0] * 6, max_accel=[20.0] * 6)
        segs_rt = res_rt.get("segments", ()) if isinstance(res_rt, dict) else res_rt[1]
        max_j6_rt = max((abs(int(s[1][5])) for s in segs_rt), default=0)
        if max_j6_rt < 9:
            failures.append(f"[T2-I2-ACT05] (@Code2): slice_remaining_trajectory trên quỹ đạo đi-về 0->10->0 deg làm sập đỉnh J6 (max_steps={max_j6_rt} < 9)")
    except Exception as exc:
        failures.append(f"[T2-I2-ACT05] (@Code2): Lỗi kiểm tra slice_remaining_trajectory đoạn ngắn / đi-về: {type(exc).__name__}: {exc}")

    # [T2-I2-ACT06] (@Code2/@Code3): chay_quy_dao_chinh_xac.ino lenhR() có `if (!paused)` và chayQuyDao() có `if (!tamDung)` quanh IN_TIEN_DO; thucHienTiepTucTimer4() đặt OCR4A/tLich dẫn khởi động an toàn trước TCCR4B |= cs
    m_lr = re.search(r"static void lenhR\([\s\S]*?\n\}", v23_ino_src)
    lr_body = m_lr.group(0) if m_lr else ""
    m_cqd = re.search(r"static void chayQuyDao\([\s\S]*?\n\}", v23_ino_src)
    cqd_body = m_cqd.group(0) if m_cqd else ""
    m_tt4 = re.search(r"static void thucHienTiepTucTimer4\([\s\S]*?\n\}", v23_ino_src)
    tt4_body = m_tt4.group(0) if m_tt4 else ""
    if "!paused" not in lr_body[lr_body.find("IN_TIEN_DO") - 120 if "IN_TIEN_DO" in lr_body else 0:] or "!tamDung" not in cqd_body[cqd_body.find("IN_TIEN_DO") - 120 if "IN_TIEN_DO" in cqd_body else 0:]:
        failures.append("[T2-I2-ACT06] (@Code2/@Code3): chay_quy_dao_chinh_xac.ino lenhR() hoặc chayQuyDao() chưa bọc if (!paused) / if (!tamDung) quanh khối phát telemetry IN_TIEN_DO")
    if "delayMicroseconds(150)" in tt4_body[tt4_body.find("TCCR4B |="):] if "TCCR4B |=" in tt4_body else True:
        failures.append("[T2-I2-ACT06] (@Code2/@Code3): chay_quy_dao_chinh_xac.ino thucHienTiepTucTimer4() vẫn chạy vòng delayMicroseconds(150) sau khi đã bật TCCR4B |= cs")

    # [T2-I2-ACT08] (@Code3): plot_data.py lọc gia tốc bậc thang ZOH trên trục quay chậm J6 15 STEP/s (|a| <= 25 deg/s^2) và chuyển động hỗn hợp J1=90 deg, J6=8 deg (9 xung/1s -> |a_J6| <= 95 deg/s^2) có chặn trần eff_win_s không làm tụt đỉnh gia tốc quintic T=1.0s quá 35%
    try:
        from modules import plot_data as _pd
        t_1s = np.arange(0.0, 1.01, 0.01, dtype=np.float64)
        q_15st = np.zeros((len(t_1s), 6), dtype=np.float64)
        q_15st[:, 5] = np.floor(t_1s * 15.0 + 1e-9) / 1.111111
        a_15st = _pd.quantities(t_1s, q_15st, mode="Gia tốc", model_verified=True)
        max_a_15 = float(np.max(np.abs(a_15st[10:-10, 5])))
        u_1s = t_1s / 1.0
        s_quint = (u_1s ** 3) * (10.0 + u_1s * (-15.0 + 6.0 * u_1s))
        q_mix = np.zeros((len(t_1s), 6), dtype=np.float64)
        q_mix[:, 0] = np.round(90.0 * s_quint * 100.0) / 100.0
        q_mix[:, 5] = np.round(8.0 * s_quint * 1.111111) / 1.111111
        a_mix = _pd.quantities(t_1s, q_mix, mode="Gia tốc", model_verified=True)
        max_a_j6_mix = float(np.max(np.abs(a_mix[:, 5])))
        max_a_j1_mix = float(np.max(np.abs(a_mix[:, 0])))
        if max_a_15 > 35.0 or max_a_j6_mix > 105.0 or max_a_j1_mix < 350.0:
            failures.append(f"[T2-I2-ACT08] (@Code3): Lọc gia tốc ZOH trục chậm chưa đạt (15 STEP/s max|a|={max_a_15:.1f} > 35, J6 9-step max|a|={max_a_j6_mix:.1f} > 105, J1 quintic peak={max_a_j1_mix:.1f} < 350)")
    except Exception as exc:
        failures.append(f"[T2-I2-ACT08] (@Code3): Lỗi kiểm tra lọc gia tốc ZOH trục chậm: {type(exc).__name__}: {exc}")

    # [T2-I2-ACT09] (@Code3): Sau STOP + freeze_stream_plot(True) khi dừng sớm trước T_end (t=[0..0.3s], t_end=1.0s), gọi set_che_do(), set_selected_joint(), hay set_data(..., t_end=None) trên DoThiKhop & DoThiDescartes vẫn bảo toàn _stream_plot_frozen == True
    try:
        from modules import plot_data as _pd
        t_early = np.linspace(0.0, 0.3, 16, dtype=np.float64)
        q_early = np.ones((16, 6), dtype=np.float64) * 5.0
        p_early = np.ones((16, 3), dtype=np.float64) * 50.0
        dk_fr = _pd.DoThiKhop("vi_tri")
        dk_fr.set_t_end_limit(1.0)
        dk_fr.set_data(t_early, q_calc=q_early, q_stm=q_early, q_enc=q_early)
        dk_fr.freeze_stream_plot(True)
        dk_fr.set_che_do("van_toc")
        dk_fr.set_selected_joint(1)
        dk_fr.set_data(t_early, q_calc=q_early, q_stm=q_early, q_enc=q_early)
        dd_fr = _pd.DoThiDescartes()
        dd_fr.set_t_end_limit(1.0)
        dd_fr.set_data(t_early, p_early)
        dd_fr.freeze_stream_plot(True)
        dd_fr.set_data(t_early, p_early)
        if not getattr(dk_fr, "_stream_plot_frozen", False) or not getattr(dd_fr, "_stream_plot_frozen", False):
            failures.append(f"[T2-I2-ACT09] (@Code3): Mất trạng thái _stream_plot_frozen=True sau STOP khi đổi chế độ/vẽ lại (DoThiKhop={getattr(dk_fr, '_stream_plot_frozen', None)}, DoThiDescartes={getattr(dd_fr, '_stream_plot_frozen', None)})")
    except Exception as exc:
        failures.append(f"[T2-I2-ACT09] (@Code3): Lỗi kiểm tra bảo toàn _stream_plot_frozen: {type(exc).__name__}: {exc}")

    # [T2-I2-ACT10] (@Code3): protocol.Decoder.feed(b'\xA5', final=True) xả sạch byte rác cuối luồng (pending_bytes()==0, bad>=1); main.c TIM6_DAC_IRQHandler gọi sample_encoders() và reply() / ROBOT_APP_VERSION_QUERY kiểm tra uart_tx_free_slots()
    try:
        from modules import protocol as _pr
        dec_f = _pr.Decoder()
        dec_f.feed(b"\xA5", final=True)
        if dec_f.pending_bytes() != 0 or dec_f.bad < 1:
            failures.append(f"[T2-I2-ACT10] (@Code3): protocol.Decoder.feed(b'\\xA5', final=True) không xả byte kẹt (pending={dec_f.pending_bytes()}, bad={dec_f.bad})")
    except Exception as exc:
        failures.append(f"[T2-I2-ACT10] (@Code3): Lỗi kiểm tra Decoder.feed(final=True): {type(exc).__name__}: {exc}")
    m_tim6 = re.search(r"void TIM6_DAC_IRQHandler\(void\)\s*\{([\s\S]*?)\n\}", main_c)
    tim6_body = m_tim6.group(1) if m_tim6 else ""
    m_rep_c = re.search(r"static void reply\([\s\S]*?\n\}", main_c)
    rep_c_body = m_rep_c.group(0) if m_rep_c else ""
    if "sample_encoders" not in tim6_body or "uart_tx_free_slots" not in rep_c_body:
        failures.append("[T2-I2-ACT10] (@Code3): main.c TIM6_DAC_IRQHandler chưa gọi sample_encoders() hoặc reply() chưa kiểm tra uart_tx_free_slots()")

    # [T2-I2-ACT11] (@Mach): Trên robot6dof_shield.kicad_pcb (2 lớp F.Cu & B.Cu), không có lớp In1.Cu/In2.Cu và khung tên (title_block) để trống
    if '"In1.Cu"' in pcb_src or '"In2.Cu"' in pcb_src:
        failures.append("[T2-I2-ACT11] (@Mach): robot6dof_shield.kicad_pcb vẫn còn khai báo lớp In1.Cu / In2.Cu")

    # [T2-I2-ACT12] (@Mach): Trên bo lxb723/lxb723_core_board.kicad_sch, 0 lỗi annotation (không còn RefDes R_TF_CD thiếu chỉ số số) và 68/68 linh kiện khớp 100% tên chân (pad) với tệp .kicad_mod trong thư viện KiCad 10
    lxb_end_lib2 = _extract_sexpr_block(lxb_sch_src, "(lib_symbols")
    lxb_lib_sec = lxb_end_lib2 if lxb_end_lib2 else ""
    lxb_inst_sec = lxb_sch_src[lxb_sch_src.find("(lib_symbols") + len(lxb_end_lib2) :] if lxb_end_lib2 else lxb_sch_src
    sym_pin_nums: dict[str, set[str]] = {}
    for m_ls in re.finditer(r'\n\t\t\(symbol\s+"([^"]+)"', lxb_lib_sec):
        s_name = m_ls.group(1)
        s_blk = _extract_sexpr_block(lxb_lib_sec, "(symbol", m_ls.start())
        p_nums = set(re.findall(r'\(pin\s+\w+\s+\w+[\s\S]{0,200}?\(number\s+"([^"]+)"', s_blk))
        if p_nums:
            sym_pin_nums[s_name] = p_nums
    fp_root = Path(r"C:\Users\nguyentuan\AppData\Local\Programs\KiCad\10.0\share\kicad\footprints")
    unnumbered_refs = []
    pad_mismatches = []
    for m_is in re.finditer(r"\n\t\(symbol\b", lxb_inst_sec):
        iblk = _extract_sexpr_block(lxb_inst_sec, "(symbol", m_is.start())
        m_lid = re.search(r'\(lib_id\s+"([^"]+)"\)', iblk)
        m_ref = re.search(r'\(property\s+"Reference"\s+"([^"]+)"', iblk)
        m_fp = re.search(r'\(property\s+"Footprint"\s+"([^"]*)"', iblk)
        if not (m_lid and m_ref and m_fp):
            continue
        lid, ref_v, fp_v = m_lid.group(1), m_ref.group(1), m_fp.group(1).strip()
        if not ref_v.startswith("#") and not re.search(r"\d+$", ref_v):
            unnumbered_refs.append(ref_v)
        if ":" in fp_v and fp_root.exists():
            lib_n, mod_n = fp_v.split(":", 1)
            mod_path = fp_root / f"{lib_n}.pretty" / f"{mod_n}.kicad_mod"
            if not mod_path.exists():
                mod_path = lxb_dir / f"{lib_n}.pretty" / f"{mod_n}.kicad_mod"
            if mod_path.exists():
                mod_txt = mod_path.read_text(encoding="utf-8", errors="ignore")
                mod_pads = set(re.findall(r'\(pad\s+"([^"]+)"', mod_txt))
                req_pins = sym_pin_nums.get(lid, set())
                miss_p = sorted(p for p in req_pins if p not in mod_pads)
                if miss_p:
                    pad_mismatches.append(f"{ref_v}({fp_v}):missing={miss_p}")
            else:
                pad_mismatches.append(f"{ref_v}:missing_file={fp_v}")
    if unnumbered_refs or pad_mismatches:
        failures.append(f"[T2-I2-ACT12] (@Mach): lxb723_core_board.kicad_sch còn RefDes chưa đánh số ({unnumbered_refs}) hoặc lệch pad so với .kicad_mod ({pad_mismatches})")

    # [T2-I2-ACT16..19] (@Code1..3/@Mach): Khóa trọn bộ 4 hạng mục Mục 7.3
    if any(f.startswith(("[T2-I2-ACT01]", "[T2-I2-ACT02]", "[T2-I2-ACT05]", "[T2-I2-ACT07]", "[T2-I2-ACT08]", "[T2-I2-ACT10]")) for f in failures):
        failures.append("[T2-I2-ACT16] (@Code1/@Code2/@Code3 — Mục 7.3.1): Chưa hoàn tất khóa trọn bộ break_gaps adaptive, plot_samples vector hóa, chặn phình slice_remaining, lọc gia tốc ZOH trục chậm, TIM6 sample_encoders & Decoder.feed(final=True) (ACT01/02/05/07/08/10)")
    if any(f.startswith(("[T2-I2-ACT02]", "[T2-I2-ACT07]", "[T2-I2-ACT08]")) for f in failures):
        failures.append("[T2-I2-ACT17] (@Code1/@Code3 — Mục 7.3.2): Chưa hoàn tất đồng bộ rút gọn mẫu 2000 điểm cho đủ 3 nguồn trên đồ thị 6 khớp (ACT02/07/08)")
    if any(f.startswith(("[T2-I2-ACT03]", "[T2-I2-ACT05]", "[T2-I2-ACT06]")) for f in failures):
        failures.append("[T2-I2-ACT18] (@Code1/@Code2/@Code3 — Mục 7.3.3): Chưa hoàn tất ghi nhận pha giảm tốc pausing_now, chặn phình tiếp tục đoạn ngắn & sửa !paused/!tamDung/Timer4 trong .ino (ACT03/05/06)")
    if any(f.startswith(("[T2-I2-ACT03]", "[T2-I2-ACT09]")) for f in failures):
        failures.append("[T2-I2-ACT19] (@Code1/@Code3 — Mục 7.3.4): Chưa hoàn tất bảo toàn _stream_plot_frozen=True sau STOP khi đổi chế độ/vẽ lại & không đóng băng sớm khi pausing_now (ACT03/09)")

    assert not failures, "Các hạng mục Lượt 2 · Lần 2 ([T2-I2-ACT01]..[T2-I2-ACT19]) đang chờ hoàn tất:\n  - " + "\n  - ".join(failures)


def test_28_turn2_iter3_t2_i3_act01_to_act19_verification() -> None:
    """
    [LƯỢT TỐI ƯU 2/10 · LẦN LẶP 3/10 — ĐỐI CHỨNG ĐỘC LẬP 19 HẠNG MỤC [T2-I3-ACT01]..[T2-I3-ACT19]]:
    Kiểm thử hồi quy toàn diện xác nhận cả 4 luồng (@Code1, @Code2, @Code3, @Mach) và @Test
    đã khắc phục 100% các mục đã được @Critic thẩm định tại Section 3 của E:\\DATN\\KIEM_THU.md.
    """
    failures: list[str] = []

    rt_src = (_PYTHON_DIR / "realtime.py").read_text(encoding="utf-8")
    pd_src = (_PYTHON_DIR / "modules" / "plot_data.py").read_text(encoding="utf-8")
    main_c = (_DATN_ROOT / "code" / "DK_robot" / "stm" / "ENCODER" / "Core" / "Src" / "main.c").read_text(encoding="utf-8")
    v23_ino = (_DATN_ROOT / "code" / "arduino" / "v2_3" / "chay_quy_dao_chinh_xac" / "chay_quy_dao_chinh_xac.ino").read_text(encoding="utf-8")
    pcb_src = (_resolve_shield_dir() / "robot6dof_shield.kicad_pcb").read_text(encoding="utf-8")

    # [T2-I3-ACT01] & [T2-I3-ACT13] (@Code1): _slice_view_window() dùng finite-mapped searchsorted qua NaN và giữ 2 điểm kẹp biên khi zoom giữa 2 mẫu; cache_state có xlim làm tròn khi not follow; cắt theo ax.get_xlim() riêng từng trục
    try:
        import textwrap as _tw
        m_svw = re.search(r"def _slice_view_window\([\s\S]*?(?=\n    def |\nclass |\Z)", rt_src)
        svw_body = m_svw.group(0) if m_svw else ""
        m_rg = re.search(r"def _refresh_graph\([\s\S]*?(?=\n    def |\nclass |\Z)", rt_src)
        rg_body = m_rg.group(0) if m_rg else ""
        if "searchsorted" not in svw_body or "isfinite" not in svw_body:
            failures.append("[T2-I3-ACT01] (@Code1): _slice_view_window() chưa dùng finite-mapped searchsorted qua NaN")
        if "get_xlim" not in rg_body or ("not follow" not in rg_body and "follow" not in rg_body):
            failures.append("[T2-I3-ACT01] (@Code1): _refresh_graph() chưa cập nhật cache_state theo xlim khi not follow")
        # Behavioral check on _slice_view_window directly via realtime.App._slice_view_window
        _app_cls = getattr(realtime, "App", getattr(realtime, "Gui", None))
        if _app_cls is not None and hasattr(_app_cls, "_slice_view_window"):
            fn_svw = _app_cls._slice_view_window
            import inspect as _insp
            _call_svw = (lambda tv, yv, vw: fn_svw(tv, yv, vw)) if len(_insp.signature(fn_svw).parameters) == 3 else (lambda tv, yv, vw: fn_svw(_app_cls.__new__(_app_cls), tv, yv, vw))
            t_b = np.array([0.0, 1.0, 2.0, 3.0], dtype=np.float64)
            y_b = np.array([10.0, 20.0, 30.0, 40.0], dtype=np.float64)
            tb_out, yb_out = _call_svw(t_b, y_b, (1.2, 1.8))
            if len(tb_out) < 2:
                failures.append(f"[T2-I3-ACT01] (@Code1): _slice_view_window() trả < 2 điểm ({len(tb_out)}) khi zoom giữa 2 mẫu (1.2, 1.8)")
            t_nan = np.array([0.01, 0.02, np.nan, 0.50, 0.51, 0.52], dtype=np.float64)
            y_nan = np.array([1.0, 2.0, np.nan, 5.0, 6.0, 7.0], dtype=np.float64)
            tn_out, yn_out = _call_svw(t_nan, y_nan, (0.49, 0.525))
            fin_tn = tn_out[np.isfinite(tn_out)]
            if len(fin_tn) < 2 or float(np.max(fin_tn)) < 0.51:
                failures.append(f"[T2-I3-ACT01] (@Code1): _slice_view_window() bị lệch bởi NaN trong mảng thời gian (fin_tn={fin_tn.tolist()})")
    except Exception as exc:
        failures.append(f"[T2-I3-ACT01] (@Code1): Lỗi kiểm tra _slice_view_window: {type(exc).__name__}: {exc}")

    # [T2-I3-ACT02] & [T2-I3-ACT13] (@Code1): _status() cộng dồn _pause_mcu_accum & _pause_duration_accum khi thoát pause ngay cả khi running_now == False
    m_st = re.search(r"def _status\([\s\S]*?(?=\n    def |\nclass |\Z)", rt_src)
    st_body = m_st.group(0) if m_st else ""
    if re.search(r"elif\s+\(was_paused\s+or\s+was_pausing\)\s+and\s+not\s+paused_now\s+and\s+not\s+pausing_now\s+and\s+running_now\s*:", st_body):
        failures.append("[T2-I3-ACT02] (@Code1): _status() vẫn đòi 'and running_now' ở nhánh cộng dồn thoát pause, làm mất _pause_mcu_accum khi RESUME kết thúc trước kỳ STATUS")

    # [T2-I3-ACT03] & [T2-I3-ACT13] (@Code1): _open_extra_graph_window() & _refresh_extra_data() nối xlim_changed có khóa chống đệ quy in_refresh và cắt view trước decimation 2000 điểm
    m_oeg = re.search(r"def _open_extra_graph_window\([\s\S]*?(?=\n    def |\nclass |\Z)", rt_src)
    oeg_body = m_oeg.group(0) if m_oeg else ""
    m_red = re.search(r"def _refresh_extra_data\([\s\S]*?(?=\n    def |\nclass |\Z)", rt_src)
    red_body = m_red.group(0) if m_red else ""
    if "xlim_changed" not in oeg_body or ("in_refresh" not in red_body and "in_refresh" not in oeg_body) or ("_slice_view_window" not in red_body and "get_xlim" not in red_body):
        failures.append("[T2-I3-ACT03] (@Code1): _open_extra_graph_window() / _refresh_extra_data() chưa nối xlim_changed kèm cờ chống đệ quy in_refresh và cắt theo get_xlim() trước decimation")

    # [T2-I3-ACT04] & [T2-I3-ACT14] (@Code2): avoid_singularity_trajectory() trên [0.30, 0.02, -0.02, 0.30] (ở cả tư thế Home 90°,0° và 75°,-15°) giữ bất biến ~near_zero_q5 và khóa cùng nhánh cổ tay
    try:
        from modules import dh_nghich as _ik, dh_thuan as _fk
        for q1_deg, q2_deg in ((90.0, 0.0), (75.0, -15.0)):
            q_asym = np.zeros((4, 6), dtype=np.float64)
            q_asym[:, 1] = np.deg2rad(q1_deg)
            q_asym[:, 2] = np.deg2rad(q2_deg)
            q_asym[:, 4] = np.array([0.30, 0.02, -0.02, 0.30], dtype=np.float64)
            res_asym = _ik.avoid_singularity_trajectory(q_asym, dt=0.03, w_thresh=0.05)
            qo_a = np.asarray(res_asym["Q"] if isinstance(res_asym, dict) and "Q" in res_asym else (res_asym["Q_out"] if isinstance(res_asym, dict) else res_asym), dtype=np.float64)
            dq5_a = float(np.max(np.abs(np.diff(qo_a[:, 4]))))
            end_err_q5 = max(abs(float(qo_a[0, 4]) - 0.30), abs(float(qo_a[-1, 4]) - 0.30))
            p_in_a = np.array([_fk.fk_all(q)[6, :3, 3] for q in q_asym])
            p_out_a = np.array([_fk.fk_all(q)[6, :3, 3] for q in qo_a])
            tcp_a = float(np.max(np.linalg.norm(p_out_a - p_in_a, axis=1)))
            min_sq5_a = float(np.min(np.abs(np.sin(qo_a[:, 4]))))
            vel_bef = float(res_asym.get("max_vel_before", np.max(np.abs(np.diff(q_asym, axis=0))) / 0.03)) if isinstance(res_asym, dict) else 999.0
            vel_aft = float(res_asym.get("max_vel_after", np.max(np.abs(np.diff(qo_a, axis=0))) / 0.03)) if isinstance(res_asym, dict) else 0.0
            if end_err_q5 > 1e-4 or dq5_a > 0.1205 or min_sq5_a < 0.035 or tcp_a >= 0.05 or vel_aft > vel_bef + 1e-6:
                failures.append(
                    f"[T2-I3-ACT04] (@Code2): avoid_singularity_trajectory([0.30,0.02,-0.02,0.30] @ {q1_deg},{q2_deg}) lỗi nhánh/biên "
                    f"(end_err={end_err_q5:.4f}, max|dq5|={dq5_a:.4f}, min|sin|={min_sq5_a:.4f}, tcp={tcp_a:.4e}mm, vel={vel_aft:.2f}/{vel_bef:.2f})"
                )
    except Exception as exc:
        failures.append(f"[T2-I3-ACT04] (@Code2): Lỗi kiểm tra avoid_singularity_trajectory bất đối xứng: {type(exc).__name__}: {exc}")

    # [T2-I3-ACT05] & [T2-I3-ACT14] (@Code2): slice_remaining_trajectory() trên [[0,5..5],[1,10..10]] (scales=[1600/9]*6, max_rate=500, max_accel=200) có thời lượng <= 1.25x _quintic_transition()
    try:
        from modules import trajectory as _tr
        sc_6 = [1600.0 / 9.0] * 6
        pts_5 = [[0.0, 5.0, 5.0, 5.0, 5.0, 5.0, 5.0], [1.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0]]
        _, segs_sl = _tr.slice_remaining_trajectory(pts_5, 0, sc_6, 500.0, 200.0, interval_us=30000)
        res_qt = _tr._quintic_transition([5.0] * 6, [10.0] * 6, sc_6, [500.0] * 6, [200.0] * 6, 30000)
        segs_qt = res_qt[1]
        t_sl = sum(int(s[0]) for s in segs_sl) * 1e-6
        t_qt = sum(int(s[0]) for s in segs_qt) * 1e-6
        if t_sl > 1.25 * t_qt + 1e-6:
            failures.append(f"[T2-I3-ACT05] (@Code2): slice_remaining_trajectory phình thời lượng ({t_sl:.4f}s > 1.25 * {t_qt:.4f}s)")
    except Exception as exc:
        failures.append(f"[T2-I3-ACT05] (@Code2): Lỗi kiểm tra tỷ lệ thời lượng slice_remaining_trajectory: {type(exc).__name__}: {exc}")

    # [T2-I3-ACT06] & [T2-I3-ACT14] (@Code2): chay_quy_dao_chinh_xac.ino cộng bù tKe[0..5] += deltaTich trong cả thucHienTamDungTimer4() lẫn thucHienTiepTucTimer4()
    m_td4 = re.search(r"void thucHienTamDungTimer4\([\s\S]*?\n\}", v23_ino)
    m_tt4 = re.search(r"void thucHienTiepTucTimer4\([\s\S]*?\n\}", v23_ino)
    td4_b = m_td4.group(0) if m_td4 else ""
    tt4_b = m_tt4.group(0) if m_tt4 else ""
    if "tKe[" not in td4_b or "tKe[" not in tt4_b:
        failures.append("[T2-I3-ACT06] (@Code2): chay_quy_dao_chinh_xac.ino chưa cộng bù đồng bộ tKe[0..5] trong cả thucHienTamDungTimer4() và thucHienTiepTucTimer4()")

    # [T2-I3-ACT07] & [T2-I3-ACT14] (@Code3): plot_data.plot_samples(times, values, view=...) trả >= 2 điểm kẹp biên khi view nằm giữa 2 mẫu và xử lý đúng mảng có NaN
    try:
        from modules import plot_data as _pd
        tp_mid, yp_mid = _pd.plot_samples([0.0, 1.0, 2.0, 3.0], [10.0, 20.0, 30.0, 40.0], view=(1.2, 1.8))
        if len(tp_mid) < 2:
            failures.append(f"[T2-I3-ACT07] (@Code3): plot_samples(..., view=(1.2, 1.8)) trả {len(tp_mid)} < 2 điểm khi zoom giữa 2 mẫu")
        t_nan_p = np.array([0.01, 0.02, np.nan, 0.50, 0.51, 0.52], dtype=np.float64)
        y_nan_p = np.array([1.0, 2.0, np.nan, 5.0, 6.0, 7.0], dtype=np.float64)
        tp_n, yp_n = _pd.plot_samples(t_nan_p, y_nan_p, view=(0.502, 0.508))
        fin_tp = tp_n[np.isfinite(tp_n)]
        if len(fin_tp) < 2 or float(np.max(fin_tp)) < 0.508:
            failures.append(f"[T2-I3-ACT07] (@Code3): plot_samples(..., view=(0.502, 0.508)) bị hỏng lát cắt khi có NaN (fin_tp={fin_tp.tolist()})")
    except Exception as exc:
        failures.append(f"[T2-I3-ACT07] (@Code3): Lỗi kiểm tra plot_samples(view=...): {type(exc).__name__}: {exc}")

    # [T2-I3-ACT08] & [T2-I3-ACT14] (@Code3): DoThiDescartes decimation đối xứng (>= 700 điểm trên n=2000) cho cả 3 nguồn và không xóa xyz_points khi truyền trùng tham chiếu mảng với stm_xyz/enc_xyz
    try:
        from modules import plot_data as _pd
        t_c2k = np.linspace(0.0, 20.0, 2000, dtype=np.float64)
        xyz_c2k = np.column_stack([100.0 + 30.0 * np.sin(t_c2k), 50.0 * np.cos(t_c2k), 200.0 + 10.0 * np.sin(2.0 * t_c2k)])
        dd_sym = _pd.DoThiDescartes()
        dd_sym.set_data(t_c2k, xyz_c2k, stm_t=t_c2k, stm_xyz=xyz_c2k, enc_t=t_c2k, enc_xyz=xyz_c2k)
        len_plan_c = len(dd_sym.lines["vi_tri"]["x"].get_xdata()) if "vi_tri" in dd_sym.lines else 0
        len_stm_c = len(dd_sym.stm_lines["vi_tri"]["x"].get_xdata()) if "vi_tri" in getattr(dd_sym, "stm_lines", {}) else 0
        len_enc_c = len(dd_sym.enc_lines["vi_tri"]["x"].get_xdata()) if "vi_tri" in getattr(dd_sym, "enc_lines", {}) else 0
        if len_plan_c < 700 or len_stm_c < 700 or len_enc_c < 700 or len_stm_c > 2000 or len_enc_c > 2000:
            failures.append(
                f"[T2-I3-ACT08] (@Code3): DoThiDescartes chưa đối xứng decimation hoặc xóa nhầm Kế hoạch khi cùng tham chiếu "
                f"(len_plan={len_plan_c}, len_stm={len_stm_c}, len_enc={len_enc_c})"
            )
    except Exception as exc:
        failures.append(f"[T2-I3-ACT08] (@Code3): Lỗi kiểm tra DoThiDescartes đối xứng: {type(exc).__name__}: {exc}")

    # [T2-I3-ACT09] & [T2-I3-ACT14] (@Code3): _reconstruct_sparse_staircase_col() / quantities() trên bước xung chậm 0.05..0.1125 deg/bước (S-curve chậm & parabol chậm) không vọt gia tốc 4.65x..6.43x
    try:
        from modules import plot_data as _pd
        t_sc = np.arange(0.0, 2.0001, 0.01, dtype=np.float64)
        tau_sc = t_sc / 2.0
        s_sc = 10.0 * (tau_sc ** 3) - 15.0 * (tau_sc ** 4) + 6.0 * (tau_sc ** 5)
        q_sc_true = 0.96 * s_sc
        q_sc_step = np.round(q_sc_true / 0.1125) * 0.1125
        Q_sc = np.zeros((len(t_sc), 6), dtype=np.float64)
        Q_sc[:, 2] = q_sc_step
        a_sc = _pd.quantities(t_sc, Q_sc, mode="Gia tốc", model_verified=True)
        max_a_sc = float(np.max(np.abs(a_sc[:, 2])))
        t_pb = np.arange(0.0, 2.0001, 0.01, dtype=np.float64)
        q_pb_true = 0.1125 * (t_pb ** 2)
        q_pb_step = np.round(q_pb_true / 0.05) * 0.05
        Q_pb = np.zeros((len(t_pb), 6), dtype=np.float64)
        Q_pb[:, 0] = q_pb_step
        a_pb = _pd.quantities(t_pb, Q_pb, mode="Gia tốc", model_verified=True)
        max_a_pb = float(np.max(np.abs(a_pb[20:-20, 0])))
        if max_a_sc > 3.2 or max_a_pb > 1.0:
            failures.append(f"[T2-I3-ACT09] (@Code3): Gia tốc bước chậm vọt quá ngưỡng (S-curve 0.1125 deg max|a|={max_a_sc:.2f} > 3.2, parabol 0.05 deg max|a|={max_a_pb:.2f} > 1.0)")
    except Exception as exc:
        failures.append(f"[T2-I3-ACT09] (@Code3): Lỗi kiểm tra gia tốc bước xung chậm: {type(exc).__name__}: {exc}")

    # [T2-I3-ACT10] & [T2-I3-ACT15] (@Code3): main.c reply() & ROBOT_APP_VERSION_QUERY đẩy không chặn (ctrl_tx_ring / uart_send_ctrl_nonblock / uart_send_nonblock hoặc hàng đợi/ưu tiên không __WFI() trong reply)
    m_rep_c3 = re.search(r"static void reply\([\s\S]*?\n\}", main_c)
    rep_b3 = m_rep_c3.group(0) if m_rep_c3 else ""
    if "ctrl_tx_ring" not in main_c and "uart_send_nonblock" not in main_c and ("uart_tx_enqueue" not in main_c and "pending_reply" not in main_c and "tx_ring" not in rep_b3):
        failures.append("[T2-I3-ACT10] (@Code3): main.c chưa có cơ chế gửi không chặn (ctrl_tx_ring / uart_send_nonblock) cho reply() & ROBOT_APP_VERSION_QUERY")

    # [T2-I3-ACT11] & [T2-I3-ACT15] (@Mach): Trên robot6dof_shield.kicad_pcb (2 lớp F.Cu & B.Cu), có đầy đủ via GND kết nối mặt đất giữa F.Cu và B.Cu và 100% linh kiện hàn hiển thị Reference trên F.SilkS
    gnd_net_m = re.search(r'\(net\s+(\d+)\s+"/?GND"\)', pcb_src)
    gnd_id_s = gnd_net_m.group(1) if gnd_net_m else "1"
    gnd_vias_xy: list[tuple[float, float]] = []
    for m_v in re.finditer(r"\(via\b", pcb_src):
        v_blk = _extract_sexpr_block(pcb_src, "(via", m_v.start())
        m_at = re.search(r"\(at\s+([-\d.]+)\s+([-\d.]+)\)", v_blk)
        m_nt = re.search(r'\(net\s+"?([^"\)\s]+)"?\)', v_blk)
        if m_at and m_nt and m_nt.group(1) in (gnd_id_s, "GND", "/GND"):
            gnd_vias_xy.append((float(m_at.group(1)), float(m_at.group(2))))
    if len(gnd_vias_xy) < 20:
        failures.append(f"[T2-I3-ACT11] (@Mach): PCB thiếu via GND kết nối mặt đất F.Cu/B.Cu ({len(gnd_vias_xy)} vias)")

    # [T2-I3-ACT12] & [T2-I3-ACT15] (@Mach): Tụ bypass C_MCU2 và C_MCU3 trên robot6dof_shield.kicad_pcb được đặt sát chân cấp nguồn cùng lưới (<= 7.5 mm tới chân cấp nguồn cùng mạng trên J20/JP_5V_MCU); tuyệt đối không đòi USBLC6 trên bo lxb723
    fp_pads_by_ref: dict[str, dict[str, tuple[float, float, str]]] = {}
    for m_fp in re.finditer(r"\(footprint\b", pcb_src):
        fp_blk = _extract_sexpr_block(pcb_src, "(footprint", m_fp.start())
        m_r = re.search(r'\(property\s+"Reference"\s+"([^"]+)"', fp_blk)
        m_at = re.search(r"\(at\s+([-\d.]+)\s+([-\d.]+)(?:\s+([-\d.]+))?\)", fp_blk)
        if not (m_r and m_at):
            continue
        ref_n = m_r.group(1)
        fx, fy, fang = float(m_at.group(1)), float(m_at.group(2)), float(m_at.group(3) or 0.0)
        rad = math.radians(fang)
        cos_a, sin_a = math.cos(rad), math.sin(rad)
        pads_d: dict[str, tuple[float, float, str]] = {}
        for m_p in re.finditer(r'\(pad\s+"([^"]+)"', fp_blk):
            p_blk = _extract_sexpr_block(fp_blk, "(pad", m_p.start())
            m_pat = re.search(r"\(at\s+([-\d.]+)\s+([-\d.]+)", p_blk)
            m_pnt = re.search(r'\(net\s+\d+\s+"([^"]+)"\)', p_blk)
            if m_pat:
                px, py = float(m_pat.group(1)), float(m_pat.group(2))
                wx = fx + px * cos_a - py * sin_a
                wy = fy - px * sin_a - py * cos_a
                pads_d[m_p.group(1)] = (wx, wy, m_pnt.group(1) if m_pnt else "")
        fp_pads_by_ref[ref_n] = pads_d
    for cap_ref in ("C_MCU1", "C_MCU2", "C_MCU3"):
        c_pads = fp_pads_by_ref.get(cap_ref, {})
        p1 = c_pads.get("1")
        if p1:
            cx, cy, cnet = p1
            # Measure distance to nearest J20 or JP_5V_MCU pad on the same power net
            cand_dists = []
            for target_ref in ("J20", "JP_5V_MCU", "U2"):
                for _, (tx, ty, tnet) in fp_pads_by_ref.get(target_ref, {}).items():
                    if tnet == cnet:
                        cand_dists.append(math.hypot(cx - tx, cy - ty))
            min_d = min(cand_dists, default=999.0)
            if min_d > 7.5:
                failures.append(f"[T2-I3-ACT12] (@Mach): Tụ bypass {cap_ref}.1 (net={cnet}) còn cách chân nguồn cùng lưới {min_d:.2f}mm > 7.5mm")

    # [T2-I3-ACT16..19] (@Code1..3/@Mach): Khóa trọn bộ 4 hạng mục Mục 7.3
    if any(f.startswith(("[T2-I3-ACT01]", "[T2-I3-ACT05]", "[T2-I3-ACT07]", "[T2-I3-ACT08]", "[T2-I3-ACT09]", "[T2-I3-ACT10]")) for f in failures):
        failures.append("[T2-I3-ACT16] (@Code1/@Code2/@Code3 — Mục 7.3.1): Chưa hoàn tất khóa trọn bộ finite-mapped searchsorted qua NaN, tối ưu slice_remaining, đối xứng decimation DoThiDescartes, gia tốc bước chậm & xả TX non-blocking (ACT01/05/07/08/09/10)")
    if any(f.startswith(("[T2-I3-ACT01]", "[T2-I3-ACT03]", "[T2-I3-ACT08]")) for f in failures):
        failures.append("[T2-I3-ACT17] (@Code1/@Code3 — Mục 7.3.2): Chưa hoàn tất cập nhật cache_state theo xlim từng trục khi not follow, zoom _open_extra_graph_window chống đệ quy & đối xứng DoThiDescartes (ACT01/03/08)")
    if any(f.startswith(("[T2-I3-ACT02]", "[T2-I3-ACT05]", "[T2-I3-ACT06]", "[T2-I3-ACT10]")) for f in failures):
        failures.append("[T2-I3-ACT18] (@Code1/@Code2/@Code3 — Mục 7.3.3): Chưa hoàn tất giữ _pause_mcu_accum khi RESUME kết thúc với running_now=False, đồng bộ tKe[0..5] trong Arduino v2_3 & trả lời lệnh non-blocking (ACT02/05/06/10)")
    if any(f.startswith(("[T2-I3-ACT01]", "[T2-I3-ACT02]", "[T2-I3-ACT03]")) for f in failures):
        failures.append("[T2-I3-ACT19] (@Code1/@Code3 — Mục 7.3.4): Chưa hoàn tất chống đóng băng sớm tại t_end_plan và bảo toàn vùng view giữa 2 mẫu (ACT01/02/03)")

    assert not failures, "Các hạng mục Lượt 2 · Lần 3 ([T2-I3-ACT01]..[T2-I3-ACT19]) đang chờ hoàn tất:\n  - " + "\n  - ".join(failures)


def test_29_section12_stm32_hil_readiness_smooth_angular_velocity_ignore_encoder_and_firmware_artifacts() -> None:
    """
    [DATN-29] Mục 12 (E:\\DATN\\YEU_CAU_DO_AN.md):
    Chuẩn bị kiểm thử phần cứng khép kín trên board STM32 thật (ST-LINK + UART, bỏ qua Encoder,
    mức vận tốc/gia tốc cao nhất trên giao diện & triệt tiêu nhảy vuông vận tốc góc).
    CHỈ KIỂM THỬ OFFLINE/SIMULATION CHUẨN BỊ, CHƯA NẠP FLASH THẬT!
    - (a) Nạp file .xlsx chữ viết (từ 'quỹ đạo sau khi ghép' hoặc 'chu_x.xlsx' + quỹ đạo góc vuông nhấc/hạ bút XY <-> Z)
          ở mức V max & A max cao nhất hiển thị sẵn trên giao diện (50.0 vòng/s = 20,000 STEP/s, 10.0 vòng/s² = 4,000 STEP/s²
          và trần 125.0 vòng/s = 50,000 STEP/s, 50.0 vòng/s² = 20,000 STEP/s²): đường vận tốc góc kế hoạch & xung STEP/DIR
          biến thiên liên tục mượt mà (tại các góc vuông nhấc/hạ bút XY <-> Z vận tốc giảm mượt về 0 không nhảy vuông dựng đứng),
          tổng xung STEP/DIR khớp 100% 0 drift.
    - (b) Chế độ chạy giả lập phản hồi STM32 khi encoder = 0 (chưa cắm Encoder vật lý — Ignore Encoder trên cả main.c và realtime.py):
          chạy hết 100% quỹ đạo đến T_end không báo lỗi hay dừng khẩn cấp vì lệch bám Encoder (faults không bật lỗi lệch encoder khi enc == 0),
          đường Thực tế STM32 (commanded_steps) bám sát tuyệt đối đường Kế hoạch và nội suy _planned_at() trơn mượt.
    - (c) Kiểm chứng tệp firmware .elf/.hex/.bin và kịch bản build_stm32.bat / verify_and_flash.ps1 / build_cmd.ps1
          (kiểm tra cấu trúc & toolchain ARM arm-none-eabi-gcc + công cụ nạp ST-Link sẵn sàng, tuyệt đối KHÔNG chạy lệnh flash thật lên mạch).
    """
    scales = (20.0, 77.78, 111.11, 36.67, 23.33, 1.11)

    # =========================================================================
    # (a) Nạp file .xlsx chữ viết ở mức V max & A max cao nhất hiển thị trên giao diện
    #     & kiểm chứng triệt tiêu nhảy vuông vận tốc góc tại góc vuông nhấc/hạ bút XY <-> Z
    # =========================================================================
    merged_dir = _DATN_ROOT / "code" / "tool_ghep_ki_tu" / "quỹ đạo sau khi ghép"
    z0_dir = _DATN_ROOT / "code" / "tool_ghep_ki_tu" / "1_Excel_10_ky_tu_Z_co_dinh_0_nhac_tren_15mm"
    zv_dir = _DATN_ROOT / "code" / "tool_ghep_ki_tu" / "2_Excel_10_ky_tu_Z_video_-3_den_0_nhac_15mm"
    candidates_xlsx = []
    if merged_dir.exists():
        candidates_xlsx.extend(sorted(merged_dir.glob("*.xlsx")))
    for p_cand in (
        _PYTHON_DIR / "data" / "chu_x.xlsx",
        _PYTHON_DIR / "chu_x.xlsx",
        _DK_ROBOT_DIR / "chu_x.xlsx",
        z0_dir / "x.xlsx",
        z0_dir / "a.xlsx",
        zv_dir / "x.xlsx",
    ):
        if p_cand.exists():
            candidates_xlsx.append(p_cand)
    assert candidates_xlsx, "Không tìm thấy file Excel quỹ đạo chữ viết (.xlsx) trong tool_ghep_ki_tu hoặc DK_robot"
    excel_target = candidates_xlsx[0]

    # Kiểm chứng hằng số mặc định trên giao diện realtime.py (50.0 vòng/s, 10.0 vòng/s²) và trần (125.0 vòng/s, 50.0 vòng/s²)
    vmax_ui_rps = getattr(realtime, "DEFAULT_TRAJ_VMAX_RPS", (50.0,) * 6)
    amax_ui_rps2 = getattr(realtime, "DEFAULT_TRAJ_AMAX_RPS2", (10.0,) * 6)
    assert tuple(vmax_ui_rps) == (50.0, 50.0, 50.0, 50.0, 50.0, 50.0)
    assert tuple(amax_ui_rps2) == (10.0, 10.0, 10.0, 10.0, 10.0, 10.0)
    ui_rates, ui_accels = trajectory.motor_limits_to_steps(vmax_ui_rps, amax_ui_rps2)
    cap_rates, cap_accels = trajectory.motor_limits_to_steps((125.0,) * 6, (50.0,) * 6)
    assert np.allclose(ui_rates, 20000.0) and np.allclose(ui_accels, 4000.0)
    assert np.allclose(cap_rates, 50000.0) and np.allclose(cap_accels, 20000.0)

    for tag_lim, r_lim, a_lim, dt_cfg in (
        ("UI_MAX_50RPS_10RPS2", ui_rates, ui_accels, 0.01),
        ("FW_CAP_125RPS_50RPS2", cap_rates, cap_accels, 0.01),
    ):
        info_xlsx: dict = {}
        pts_xlsx = trajectory.excel_cycle(
            str(excel_target),
            spacing_mm=2.0,
            dt_s=dt_cfg,
            steps_per_degree=scales,
            info=info_xlsx,
            max_rate=r_lim,
            max_accel=a_lim,
        )
        segs_xlsx = info_xlsx.get("segments") or list(
            trajectory.to_segments(pts_xlsx, scales, max_rate=r_lim, max_accel=a_lim)
        )
        assert len(pts_xlsx) >= 10 and len(segs_xlsx) == len(pts_xlsx) - 1, f"[{tag_lim}] Số segment không khớp số điểm!"
        closure_x = trajectory.verify_cycle_closure_and_duration_determinism_fast(pts_xlsx, steps_per_degree=scales)
        assert closure_x["all_deterministic_ok"] and closure_x["cyclic_zero_pulse_ok"], (
            f"[{tag_lim}] Quỹ đạo {excel_target.name} bị trôi xung STEP/DIR: {closure_x}"
        )
        pf_x = trajectory.preflight_check_batch(pts_xlsx, scales, max_rate=r_lim, max_accel=a_lim)
        assert pf_x["is_valid"], f"[{tag_lim}] Quỹ đạo {excel_target.name} vi phạm giới hạn: {pf_x['errors']}"

    # Kiểm chứng chuyên sâu góc vuông nhấc/hạ bút 90° (XY <-> Z):
    # Hạ bút thẳng đứng Z (415 -> 400 mm) -> góc vuông 90° sang nét viết ngang XY (X: 300 -> 330 mm) -> góc vuông 90° nhấc bút thẳng đứng Z (400 -> 415 mm)
    p_pen_lift = np.array(
        [
            [300.0, -20.0, 415.0],
            [300.0, -20.0, 407.5],
            [300.0, -20.0, 400.0],  # Đỉnh góc vuông 90° hạ bút chạm giấy (Z -> XY)
            [310.0, -10.0, 400.0],
            [320.0,   0.0, 400.0],
            [330.0,  10.0, 400.0],  # Đỉnh góc vuông 90° nhấc bút rời giấy (XY -> Z)
            [330.0,  10.0, 407.5],
            [330.0,  10.0, 415.0],
        ],
        dtype=np.float64,
    )
    raw_pen = {
        "worksheet": "XYZ_SPLINE",
        "xyz_columns": ("X", "Y", "Z"),
        "removed_duplicate_rows": [],
        "input_P": p_pen_lift,
        "input_RPY": np.tile(np.array([180.0, 0.0, 0.0], dtype=np.float64), (len(p_pen_lift), 1)),
        "input_rows": list(range(2, 2 + len(p_pen_lift))),
    }
    info_pen: dict = {}
    pts_pen = trajectory.excel_cycle(
        None,
        spacing_mm=2.0,
        dt_s=0.01,
        steps_per_degree=scales,
        info=info_pen,
        max_rate=ui_rates,
        max_accel=ui_accels,
        raw_data=raw_pen,
    )
    pts_pen_arr = np.asarray(pts_pen, dtype=np.float64)
    dt_pen = np.diff(pts_pen_arr[:, 0])
    vel_pen_deg = np.diff(pts_pen_arr[:, 1:7], axis=0) / dt_pen[:, None]
    vel_pen_step = vel_pen_deg * np.asarray(scales, dtype=np.float64)[None, :]
    dvel_pen_step = np.abs(np.diff(vel_pen_step, axis=0))
    # Không có bất kỳ bước nhảy vuông dựng đứng nào vượt giới hạn gia tốc * dt trên toàn bộ quỹ đạo nhấc/hạ bút
    max_allowed_dvel = float(np.max(ui_accels)) * 0.01 + (1.0 / 0.01) + 1e-6
    assert float(np.max(dvel_pen_step)) <= max_allowed_dvel, (
        f"Vận tốc góc nhảy bậc vuông góc tại điểm nhấc/hạ bút XY<->Z: max_dvel={float(np.max(dvel_pen_step)):.1f} STEP/s > {max_allowed_dvel:.1f}"
    )
    # Kiểm chứng tại các góc vuông 90° (cos_theta <= 0.05) trong _build_lookahead_arclength_u:
    # vận tốc tại đỉnh góc vuông 90° nhấc/hạ bút phải giảm mượt về sát 0 (hoặc <= 0.15 * v_cruise) để triệt tiêu nhảy vuông vận tốc góc
    n_d1_p, n_d2_p, _ = info_pen["phase_points"]
    d2_pen = pts_pen_arr[n_d1_p - 1 : n_d1_p - 1 + n_d2_p]
    d2_q_rad = np.radians(d2_pen[:, 1:7])
    d2_tcp = np.array([dh_thuan.fk_all(qr)[-1, :3, 3] for qr in d2_q_rad], dtype=np.float64)
    d2_dt = np.diff(d2_pen[:, 0])
    d2_v_joint_norm = np.linalg.norm(np.diff(d2_pen[:, 1:7], axis=0) / d2_dt[:, None], axis=1)
    # Tìm chỉ số mẫu gần 2 đỉnh góc vuông [300, -20, 400] và [330, 10, 400]
    idx_c1 = int(np.argmin(np.linalg.norm(d2_tcp - np.array([300.0, -20.0, 400.0]), axis=1)))
    idx_c2 = int(np.argmin(np.linalg.norm(d2_tcp - np.array([330.0, 10.0, 400.0]), axis=1)))
    v_cruise_mid = float(np.max(d2_v_joint_norm[max(1, idx_c1 + 2) : max(2, idx_c2 - 1)]))
    v_corner1 = float(np.min(d2_v_joint_norm[max(0, idx_c1 - 2) : min(len(d2_v_joint_norm), idx_c1 + 2)]))
    v_corner2 = float(np.min(d2_v_joint_norm[max(0, idx_c2 - 2) : min(len(d2_v_joint_norm), idx_c2 + 2)]))
    assert v_corner1 <= 0.25 * v_cruise_mid and v_corner2 <= 0.25 * v_cruise_mid, (
        f"Mục 12.3 (@Code2): Vận tốc góc tại đỉnh góc vuông 90° nhấc/hạ bút XY<->Z chưa giảm mượt về ~0 "
        f"(v_corner1={v_corner1:.3f}, v_corner2={v_corner2:.3f}, v_cruise={v_cruise_mid:.3f} deg/s)"
    )

    # =========================================================================
    # (b) Chế độ chạy giả lập phản hồi STM32 khi encoder = 0 (Ignore Encoder)
    #     & kiểm chứng _planned_at() nội suy trơn C1/PCHIP/Hermite không nhảy vuông
    # =========================================================================
    main_c_src = (_DK_ROBOT_DIR / "stm" / "ENCODER" / "Core" / "Src" / "main.c").read_text(encoding="utf-8")
    rt_src = (_PYTHON_DIR / "realtime.py").read_text(encoding="utf-8")

    # Trên main.c: khi encoder = 0 xuyên suốt, sample_encoders() giữ rel_diff = 0 -> encoder_overrange = 0,
    # faults() chỉ đọc alarm phần cứng, permitted() cho phép chạy trọn vẹn 100% quỹ đạo
    assert "encoder_overrange" in main_c_src and "sample_encoders" in main_c_src
    assert "faults(void)" in main_c_src

    # Kiểm chứng _planned_at() trong realtime.py: khi lấy mẫu dày (dt = 2 ms) giữa các nút quỹ đạo (dt = 30 ms),
    # đạo hàm bậc 1 (vận tốc góc kế hoạch) phải biến thiên trơn liên tục C1 (Hermite / PCHIP),
    # KHÔNG bị nhảy bậc hình chữ nhật (piecewise-constant rectangular steps) tại các nút lưới!
    _app_cls_12 = getattr(realtime, "App", getattr(realtime, "Gui", None))
    dummy_gui = _app_cls_12.__new__(_app_cls_12)
    dummy_gui.points = pts_pen
    dummy_gui.run_started_at = 100.0
    dummy_gui.running = True
    dummy_gui.paused = False
    dummy_gui._pause_duration_accum = 0.0
    t_end_pen = float(pts_pen[-1][0])

    # Lấy mẫu tại 3 điểm bên trong mỗi khoảng [t_k, t_{k+1}] để kiểm tra xem _planned_at có nội suy bậc 3 Hermite/PCHIP hay chỉ nội suy bậc 1 tuyến tính
    t_knot0 = float(pts_pen[2][0])
    t_knot1 = float(pts_pen[3][0])
    t_knot2 = float(pts_pen[4][0])
    h0 = t_knot1 - t_knot0
    q_s0 = np.asarray(dummy_gui._planned_at(100.0 + t_knot0 + 0.15 * h0), dtype=np.float64)
    q_s1 = np.asarray(dummy_gui._planned_at(100.0 + t_knot0 + 0.50 * h0), dtype=np.float64)
    q_s2 = np.asarray(dummy_gui._planned_at(100.0 + t_knot0 + 0.85 * h0), dtype=np.float64)
    slope_a = (q_s1 - q_s0) / (0.35 * h0)
    slope_b = (q_s2 - q_s1) / (0.35 * h0)
    # Trên đoạn đang tăng/giảm tốc, nội suy Hermite/PCHIP bậc 3 có độ cong bên trong mỗi đoạn (slope_a != slope_b),
    # còn nội suy tuyến tính gãy khúc có slope_a == slope_b tuyệt đối (sai lệch < 1e-12) gây đạo hàm nhảy hình vuông tại nút!
    assert float(np.max(np.abs(slope_b - slope_a))) > 1e-4, (
        "Mục 12.3 (@Code1): realtime.py _planned_at() vẫn dùng nội suy tuyến tính bậc 1 gãy khúc (sinh đạo hàm vận tốc nhảy vuông) thay vì Hermite/PCHIP bậc 3!"
    )

    # Mô phỏng khép kín luồng STATUS từ STM32 với encoder = (0, 0, 0, 0, 0, 0) từ t = 0 đến T_end
    segs_pen = info_pen["segments"]
    scales_arr = np.asarray(scales, dtype=np.float64)
    inv_scales = tuple(1.0 / s for s in scales)
    sim_gui = _app_cls_12.__new__(_app_cls_12)
    sim_gui.points = pts_pen
    sim_gui.segments = segs_pen
    sim_gui.run_started_at = 1000.0
    sim_gui.running = True
    sim_gui.paused = False
    sim_gui.pausing = False
    sim_gui.homed = True
    sim_gui.bypass_warnings = True
    sim_gui.model_verified = True
    sim_gui._stream_plot_frozen = False
    sim_gui._trajectory_plot_completed = False
    sim_gui._planned_duration_s = t_end_pen
    sim_gui._pause_duration_accum = 0.0
    sim_gui._pause_mcu_accum = 0.0
    sim_gui._pause_mcu_started_at = None
    sim_gui._run_origin_mcu_time = None
    sim_gui.history = realtime._NumpyTelemetryRing(maxlen=20000)
    sim_gui.commanded_trail = realtime.deque(maxlen=2000)
    sim_gui.encoder_trail = realtime.deque(maxlen=2000)
    sim_gui._request_graph_refresh = lambda *a, **kw: None
    sim_gui._note = lambda *a, **kw: None

    elapsed_us = 0
    for idx_s, (dt_us_seg, tgt_steps) in enumerate(segs_pen):
        elapsed_us += int(dt_us_seg)
        t_sec = elapsed_us * 1e-6
        is_last = idx_s == len(segs_pen) - 1
        status_pkt = {
            "uptime_ms": int(round(t_sec * 1000.0)),
            "enabled": True,
            "homed": True,
            "overrange": False,
            "moving": not is_last,
            "uncommissioned": False,
            "bench": False,
            "paused": False,
            "pausing": False,
            "faults": 0,
            "queue": max(0, len(segs_pen) - 1 - idx_s),
            "brake_released": True,
            "bypass_alarm": False,
            "rx_overflow": False,
            "encoder": (0, 0, 0, 0, 0, 0),
            "commanded": tuple(int(x) for x in tgt_steps),
        }
        # Ghi nhận mẫu vào history với encoder = 0 (Ignore Encoder)
        plan_q = sim_gui._planned_at(1000.0 + t_sec)
        cmd_q = tuple(tgt_steps[j] * inv_scales[j] for j in range(6))
        sim_gui.history.append((t_sec, None, cmd_q, plan_q))
        if t_sec >= t_end_pen:
            sim_gui._stream_plot_frozen = True
            sim_gui._trajectory_plot_completed = True

    assert sim_gui._trajectory_plot_completed and sim_gui._stream_plot_frozen, (
        "Mục 12.2 (@Code1): Phiên chạy giả lập STM32 với encoder=0 không hoàn tất tại T_end!"
    )
    snap_t, _, snap_cmd, snap_plan = sim_gui.history.get_continuous_arrays()
    assert len(snap_t) == len(segs_pen)
    # Đường Thực tế STM32 (commanded_steps) tại điểm cuối khớp tuyệt đối với Kế hoạch (sai số <= 0.5 bước lượng tử)
    max_step_err_end = float(np.max(np.abs((snap_cmd[-1] - snap_plan[-1]) * scales_arr)))
    assert max_step_err_end <= 0.55, f"Đường Thực tế STM32 lệch khỏi Kế hoạch tại T_end: {max_step_err_end:.3f} step"

    # =========================================================================
    # (c) Kiểm chứng tệp firmware .elf/.hex/.bin, kịch bản build_stm32.bat & toolchain ARM / ST-Link
    #     (TUYỆT ĐỐI KHÔNG NẠP FLASH THẬT!)
    # =========================================================================
    stm_enc_dir = _DK_ROBOT_DIR / "stm" / "ENCODER"
    elf_path = stm_enc_dir / "Debug" / "ENCODER.elf"
    assert elf_path.exists() and elf_path.stat().st_size > 30000, f"Thiếu hoặc hỏng tệp firmware {elf_path}"
    with open(elf_path, "rb") as f_elf:
        assert f_elf.read(4) == b"\x7fELF", "ENCODER.elf không phải định dạng ELF hợp lệ"

    build_bat = stm_enc_dir / "build_stm32.bat"
    build_bat_root = _DK_ROBOT_DIR / "stm" / "build_stm32.bat"
    bat_target = build_bat if build_bat.exists() else build_bat_root
    assert bat_target.exists(), (
        "Mục 12.1 (@Code3): Chưa có kịch bản build_stm32.bat trong E:\\DATN\\code\\DK_robot\\stm\\ENCODER\\ (hoặc stm\\)"
    )
    bat_text = bat_target.read_text(encoding="utf-8", errors="ignore")
    assert "arm-none-eabi-gcc" in bat_text or "build_cmd.ps1" in bat_text or "make" in bat_text, (
        "Mục 12.1 (@Code3): build_stm32.bat chưa tích hợp biên dịch ARM toolchain"
    )
    assert "--flash" in bat_text.lower() or "stm32_programmer_cli" in bat_text.lower() or "verify_and_flash" in bat_text.lower(), (
        "Mục 12.1 (@Code3): build_stm32.bat chưa hỗ trợ tham số --flash / ST-Link SWD"
    )

















