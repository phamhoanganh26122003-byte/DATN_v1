"""Unit test cho C6: cong tac V42.4/V42.5, 2a khong doi goc tren giay, B3x <= 1 deg, B1 Z <= 1.60 mm, IK_OK, va goi goc khong doi."""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("MPLBACKEND", "Agg")
sys.dont_write_bytecode = True

TOOL_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = TOOL_ROOT.parent
V424_ROOT = REPO_ROOT / "xu_ly_anh" / "GOI_THU_PHAP_V42_4_20261213" / "HE_THONG" / "CHUONG_TRINH"
V425_ROOT = TOOL_ROOT / "xu_ly_anh_v425"
ROBOT_V22_DIR = REPO_ROOT / "xu_ly_anh" / "GOI_THU_PHAP_V42_4_20261213" / "HE_THONG" / "ROBOT_V2_2"
TOOL_CACHE_DIR = TOOL_ROOT / ".cache_chu"

if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from tich_hop import ghep_chu as gc_mod  # noqa: E402
from tich_hop.ghep_chu import tao_quy_dao  # noqa: E402


class TestC6V425GocChuan(unittest.TestCase):
    def test_goi_goc_v424_khong_bi_sua_sha1(self) -> None:
        expected = {
            "core/v42_noi_thang.py": "4a0f708c",
            "core/v42_diem_sach.py": "7466cf47",
            "core/expressive_path.py": "88a9910b",
            "core/robot_compose.py": "7c91eb67",
            "configs/tool_config.json": "482371e9",
        }
        for rel, prefix in expected.items():
            p = V424_ROOT / rel
            self.assertTrue(p.is_file(), f"Thieu file goi goc: {p}")
            digest = hashlib.sha1(p.read_bytes()).hexdigest()
            self.assertTrue(digest.startswith(prefix), f"SHA-1 {rel} bi thay doi: {digest} != {prefix}...")

    def test_cong_tac_phien_ban_va_2a_khong_doi_goc_tren_giay(self) -> None:
        env_no_xla = {k: v for k, v in os.environ.items() if k != "TOOL_TICH_HOP_XLA_VERSION"}
        with patch.dict(os.environ, env_no_xla, clear=True):
            self.assertEqual(gc_mod.lay_phien_ban_xla_mac_dinh(), "V42.5")

        qd4 = tao_quy_dao("I", co_chu_mm=40.0, cfg={"phien_ban_xu_ly_anh": "V42.4"})
        qd5 = tao_quy_dao("I", co_chu_mm=40.0, cfg={"phien_ban_xu_ly_anh": "V42.5"})
        self.assertEqual(qd4.meta["phien_ban_xu_ly_anh"], "V42.4")
        self.assertEqual(qd5.meta["phien_ban_xu_ly_anh"], "V42.5")
        self.assertNotEqual(qd4.meta["sha1_xu_ly_anh"]["tong_hop"], qd5.meta["sha1_xu_ly_anh"]["tong_hop"])
        self.assertTrue(qd5.meta["ik"]["ok"])
        self.assertEqual(qd5.meta["ik"]["jump_count"], 0)

        from tich_hop.dieu_khien import kiem_tra_quy_dao

        qd5_a = tao_quy_dao("A", co_chu_mm=40.0, cfg={"phien_ban_xu_ly_anh": "V42.5"})
        kh5_a = kiem_tra_quy_dao(qd5_a, bu_truoc=False)
        self.assertTrue(kh5_a.ok, f"Kiem tra quy dao V42.5 that bai: {kh5_a.issues}")
        qd5_a_cu = tao_quy_dao("A", co_chu_mm=40.0, cfg={"phien_ban_xu_ly_anh": "V42.5", "nguon_datn": "datn_v1"})
        kh5_a_cu = kiem_tra_quy_dao(qd5_a_cu, v_max_rps=50.0, a_max_rps2=10.0, bu_truoc=False, nguon_datn="datn_v1")
        self.assertTrue(kh5_a_cu.ok, f"Kiem tra quy dao V42.5 (datn_v1) that bai: {kh5_a_cu.issues}")

        with self.assertRaises(ValueError):
            tao_quy_dao("I", co_chu_mm=40.0, cfg={"phien_ban_xu_ly_anh": "V99.9"})

        # Kiem truc tiep stabilize_touchdown_lift_angles cua V42.5 khong sua diem tren giay
        mods5 = gc_mod._load_xu_ly_anh_modules("V42.5")
        rde5 = mods5["robot_d1_export"]
        t = np.linspace(0.0, 1.0, 12)
        P = np.column_stack([np.linspace(0.0, 20.0, 12), np.zeros(12), np.array([-3.0, -1.0, 1.0, 2.0, 2.0, -2.0, -2.0, 1.5, 2.0, 1.5, -1.0, -3.0])])
        A = np.column_stack([np.linspace(-0.2, 0.3, 12), np.zeros(12), np.ones(12)])
        A /= np.linalg.norm(A, axis=1, keepdims=True)
        out = rde5.stabilize_touchdown_lift_angles({"t": t, "P": P, "A": A}, {})
        on = P[:, 2] > 0.01
        np.testing.assert_allclose(out["A"][on], A[on], atol=1e-12)
        np.testing.assert_allclose(out["P"][on], P[on], atol=1e-12)
        self.assertFalse(bool(np.any(out["touchdown_lift_adjusted_mask"])))

    def test_ky_tu_kho_v425_dat_b3x_va_z_an_toan(self) -> None:
        mods5 = gc_mod._load_xu_ly_anh_modules("V42.5")
        rc5 = mods5["robot_compose"]
        rde5 = mods5["robot_d1_export"]
        d1p5 = mods5["d1_preview"]
        nv5 = mods5["nib_view"]
        vp5 = mods5["v21_plan"]

        old_cp = d1p5.composed_preview
        old_rs = rc5.render_simulation
        old_rn = nv5.render_nib
        old_dcp = rc5._disk_cache_paths

        def _tool_cache(tool_root: Path, rd: Path, cfg_sig: str):
            key = hashlib.sha256(
                f"{rc5._DISK_CACHE_VERSION}|{rc5._run_files_sig(rd)}|{cfg_sig}".encode("utf-8")
            ).hexdigest()[:24]
            return TOOL_CACHE_DIR / f"letter_{key}.npz", TOOL_CACHE_DIR / f"letter_{key}.json"

        cfg = dict(rde5.DEFAULTS)
        cfg.update(json.loads((V425_ROOT / "configs" / "tool_config.json").read_text("utf-8"))["robot_d1_export"])
        cfg.update(
            v21_dir=str(ROBOT_V22_DIR),
            planner_dir=str(ROBOT_V22_DIR),
            letter_data_root=str(V424_ROOT),
            letter_disk_cache=True,
        )

        d1p5.composed_preview = lambda *a, **kw: (None, None, {})
        rc5.render_simulation = lambda *a, **kw: {}
        nv5.render_nib = lambda *a, **kw: {}
        rc5._disk_cache_paths = _tool_cache
        try:
            for ch in ("I", "Ô", "R", "D", "Ê", "Ơ", "X", "Á"):
                vp5._PLAN_CACHE.clear()
                with tempfile.TemporaryDirectory() as td:
                    man = rc5.compose_text(
                        V425_ROOT,
                        ch,
                        config=cfg,
                        layout={"letter_height_mm": 40.0, "sheet": "A4", "sheet_orientation": "landscape"},
                        check_ik=True,
                        out_dir=Path(td),
                    )
                rob = man["robot"]
                fea = rob["feasibility"]
                b3x = fea["accuracy_b3x"]
                b1 = fea["accuracy_b1"]
                ffz = fea.get("full_file_z_min") or {}
                self.assertLessEqual(float(b3x["max"]), 1.0, f"{ch} B3x max={b3x['max']}")
                self.assertLessEqual(float(b1["z_mm"]["max"]), 1.60, f"{ch} B1 Z max={b1['z_mm']['max']}")
                self.assertTrue(bool(ffz.get("passes_z_safety_gate", True)), f"{ch} ffz fail")
                self.assertEqual((rob.get("ik_check_v2_1") or {}).get("status"), "IK_OK", f"{ch} v22 IK fail")
                self.assertFalse(bool((rob.get("local_z_cap") or {}).get("applied", False)), f"{ch} dung 2c")
        finally:
            d1p5.composed_preview = old_cp
            rc5.render_simulation = old_rs
            nv5.render_nib = old_rn
            rc5._disk_cache_paths = old_dcp


if __name__ == "__main__":
    unittest.main()
