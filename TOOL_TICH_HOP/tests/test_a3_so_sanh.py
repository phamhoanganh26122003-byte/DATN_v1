"""Kiểm thử hạng mục A3: tich_hop/so_sanh.py, kết quả 12 bài, CHAY_TOOL_TICH_HOP.cmd và HUONG_DAN.md."""
from __future__ import annotations

import csv
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("MPLBACKEND", "Agg")
sys.dont_write_bytecode = True

TOOL_ROOT = Path(__file__).resolve().parents[1]
RESULTS_DIR = TOOL_ROOT / "results"
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from scripts.chay_so_sanh_12_bai import _mo_phong_theo_khoi, main as chay_12_bai_main  # noqa: E402
from tich_hop.lqg.gains import DEFAULT_LQG_V2_HEADER, DEFAULT_LQR_HEADER, doc_he_so, doc_he_so_lqr  # noqa: E402
from tich_hop.lqg.mo_phong import mo_phong_3_che_do  # noqa: E402
from tich_hop.so_sanh import (  # noqa: E402
    CAM_BIEN_CHUAN,
    GHI_CHU_MO_HINH,
    NHAN_RUNG_ENCODER,
    bang_so_sanh,
    doc_log_jsonl,
    tu_mo_phong,
    ve_vao_ra_theo_khop,
)


def _chua_tu_khoa_imu(obj: object) -> bool:
    """Kiểm tra đệ quy bảo đảm cấu trúc kết quả không chứa khóa/chuỗi IMU, acc hoặc gyro."""
    if isinstance(obj, dict):
        for k, v in obj.items():
            kl = str(k).lower()
            if kl in ("imu", "imu_ok", "imu_t_us", "acc_raw", "gyro_raw") or kl.startswith("imu_"):
                return True
            if _chua_tu_khoa_imu(v):
                return True
    elif isinstance(obj, list):
        for item in obj:
            if _chua_tu_khoa_imu(item):
                return True
    return False


def _tao_log_tong_hop(tmp_dir: Path) -> Tuple[Path, Path, Path]:
    t = np.linspace(0.0, 2.0, 201)
    q_ref = 0.06 * np.sin(2.0 * np.pi * 0.5 * t)[:, None] * np.ones((1, 6))
    v_ref = 0.06 * np.pi * np.cos(2.0 * np.pi * 0.5 * t)[:, None] * np.ones((1, 6))
    q_enc = q_ref - 0.0008 + 0.00015 * np.sin(2.0 * np.pi * 18.0 * t)[:, None]
    v_enc = v_ref + 0.00015 * (2.0 * np.pi * 18.0) * np.cos(2.0 * np.pi * 18.0 * t)[:, None]
    u = 0.0004 * np.cos(2.0 * np.pi * 0.5 * t)[:, None] * np.ones((1, 6))
    xb = np.rint(t[:, None] * 10.0).astype(int) * np.ones((1, 6), dtype=int)

    # 1) Type 21 schema 2 (có v_ref, không IMU)
    p_s2 = tmp_dir / "run_type21_s2.jsonl"
    with p_s2.open("w", encoding="utf-8") as fh:
        fh.write(json.dumps({"metadata": {"schema": 2, "ctrl_mode": 2, "ap_dung": 1, "bu_truoc": True}}) + "\n")
        for k in range(len(t)):
            fh.write(json.dumps({
                "type": 21,
                "schema": 2,
                "page": 0,
                "t_us": int(round(t[k] * 1e6)),
                "mode": 2,
                "ap_dung": 1,
                "q_ref": q_ref[k].tolist(),
                "v_ref": v_ref[k].tolist(),
                "q_enc": q_enc[k].tolist(),
                "v_enc": v_enc[k].tolist(),
                "u": u[k].tolist(),
                "xung_bu": xb[k].tolist(),
            }) + "\n")

    # 2) Type 21 schema 1 (thiếu v_ref, có IMU giả phải bị bỏ qua hoàn toàn)
    p_s1 = tmp_dir / "run_type21_s1.jsonl"
    with p_s1.open("w", encoding="utf-8") as fh:
        fh.write(json.dumps({"metadata": {"schema": 1, "imu_ok": True, "ctrl_mode": 1, "ap_dung": 1}}) + "\n")
        for k in range(len(t)):
            fh.write(json.dumps({
                "type": 21,
                "schema": 1,
                "page": 0,
                "t_us": int(round(t[k] * 1e6)),
                "mode": 1,
                "ap_dung": 1,
                "imu_ok": True,
                "imu_t_us": int(round(t[k] * 1e6)),
                "acc_raw": [123, -456, 16384],
                "gyro_raw": [10, -20, 30],
                "q_ref": q_ref[k].tolist(),
                "q_enc": q_enc[k].tolist(),
                "v_enc": v_enc[k].tolist(),
                "u": u[k].tolist(),
                "xung_bu": xb[k].tolist(),
            }) + "\n")

    # 3) Type 20 cũ (t_ms, xq, yq, yw)
    p_t20 = tmp_dir / "run_type20_cu.jsonl"
    with p_t20.open("w", encoding="utf-8") as fh:
        for k in range(len(t)):
            fh.write(json.dumps({
                "type": 20,
                "t_ms": int(round(t[k] * 1e3)),
                "legacy_mode": 2,
                "xq": q_ref[k].tolist(),
                "yq": q_enc[k].tolist(),
                "yw": v_enc[k].tolist(),
                "u": u[k].tolist(),
                "xung_bu": xb[k].tolist(),
            }) + "\n")

    return p_s2, p_s1, p_t20


class TestA3SoSanh(unittest.TestCase):
    def test_doc_log_type21_schema2_schema1_va_type20_khong_imu(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            p_s2, p_s1, p_t20 = _tao_log_tong_hop(Path(td))
            for path, exp_schema in ((p_s2, 2), (p_s1, 1), (p_t20, 0)):
                lc = doc_log_jsonl(path)
                self.assertEqual(lc["schema"], exp_schema)
                cs = lc["chi_so"]
                self.assertEqual(cs["cam_bien"], CAM_BIEN_CHUAN)
                self.assertEqual(cs["nhan_rung"], NHAN_RUNG_ENCODER)
                self.assertGreater(cs["TCP_enc_RMS_mm"], 0.0)
                self.assertGreater(cs["TCP_enc_max_mm"], cs["TCP_enc_RMS_mm"])
                self.assertIsNone(cs["TCP_load_RMS_mm"])
                self.assertEqual(len(cs["e_q_RMS_rad"]), 6)
                self.assertEqual(len(cs["e_v_psd_peak_hz"]), 6)
                self.assertGreater(max(cs["e_v_psd_band_rms"]), 0.0)
                self.assertGreater(cs["xung_bu_per_s_tong"], 0.0)
                self.assertFalse(_chua_tu_khoa_imu(cs))
                self.assertFalse(_chua_tu_khoa_imu(lc["metadata"]))

    def test_bang_so_sanh_chung_mo_phong_va_log_that(self) -> None:
        t = np.linspace(0.0, 2.0, 2001)
        q_ref = 0.04 * np.sin(2.0 * np.pi * 0.5 * t)[:, None] * np.ones((1, 6))
        pd_mask = (t >= 0.2) & (t <= 1.8)
        g_v2 = doc_he_so(DEFAULT_LQG_V2_HEADER)
        lqr_v2 = doc_he_so_lqr(DEFAULT_LQR_HEADER)
        res_full = mo_phong_3_che_do(
            q_ref, t, gains=g_v2, lqr_gains=lqr_v2, but_xuong=pd_mask, bu_truoc=True, use_tau_lqg=False, luu_lich_su=True
        )
        res_slim = mo_phong_3_che_do(
            q_ref, t, gains=g_v2, lqr_gains=lqr_v2, but_xuong=pd_mask, bu_truoc=False, use_tau_lqg=False, luu_lich_su=False
        )

        with tempfile.TemporaryDirectory() as td:
            td_p = Path(td)
            p_s2, _, _ = _tao_log_tong_hop(td_p)
            runs = [
                tu_mo_phong(res_full["KHONG"], nhan="Sim KHONG+BT", bai="unit"),
                tu_mo_phong(res_full["LQR"], nhan="Sim LQR+BT", bai="unit"),
                tu_mo_phong(res_full["LQG"], nhan="Sim LQG_fw+BT", bai="unit"),
                tu_mo_phong(res_slim["LQG"], nhan="Sim LQG_slim", bai="unit"),
                doc_log_jsonl(p_s2, nhan="Log S2", bai="unit"),
            ]
            out_csv = td_p / "bang_chung.csv"
            df = bang_so_sanh(runs, xuat_csv=out_csv)
            self.assertTrue(out_csv.is_file())
            self.assertEqual(len(df), 5)
            for col in (
                "nhan",
                "nguon",
                "TCP_enc_RMS_mm",
                "TCP_load_RMS_mm",
                "e_q_RMS_J2_mrad",
                "u_RMS_max_mrad",
                "xung_bu_per_s_tong",
                "rung_enc_psd_peak_hz_J2",
                "rung_enc_psd_rms_max",
                "nhan_rung",
                "cam_bien",
                "ghi_chu",
            ):
                self.assertIn(col, df.columns)
            self.assertTrue((df["cam_bien"] == CAM_BIEN_CHUAN).all())
            self.assertTrue((df["nhan_rung"] == NHAN_RUNG_ENCODER).all())
            self.assertIn(GHI_CHU_MO_HINH, set(df["ghi_chu"]))

    def test_ve_vao_ra_theo_khop_xuat_png(self) -> None:
        t = np.linspace(0.0, 2.0, 1001)
        q_ref = 0.05 * np.sin(2.0 * np.pi * 0.5 * t)[:, None] * np.ones((1, 6))
        g_v2 = doc_he_so(DEFAULT_LQG_V2_HEADER)
        lqr_v2 = doc_he_so_lqr(DEFAULT_LQR_HEADER)
        res = mo_phong_3_che_do(q_ref, t, gains=g_v2, lqr_gains=lqr_v2, bu_truoc=True, use_tau_lqg=False, luu_lich_su=True)
        with tempfile.TemporaryDirectory() as td:
            out_png = Path(td) / "vao_ra.png"
            ve_vao_ra_theo_khop(
                [tu_mo_phong(res["KHONG"], nhan="KHONG+BT"), tu_mo_phong(res["LQG"], nhan="LQG_fw+BT")],
                out_png,
            )
            self.assertTrue(out_png.is_file())
            raw = out_png.read_bytes()
            self.assertGreater(len(raw), 10_000)
            self.assertTrue(raw.startswith(b"\x89PNG"))

    def test_chia_khoi_khop_mo_phong_day_du(self) -> None:
        g_v2 = doc_he_so(DEFAULT_LQG_V2_HEADER)
        lqr_v2 = doc_he_so_lqr(DEFAULT_LQR_HEADER)
        t = np.linspace(0.0, 48.0, 1601)
        w = 2.0 * np.pi / 12.0
        q_ref = np.column_stack([
            0.03 * np.sin(w * t),
            -0.15 + 0.03 * np.sin(w * t),
            0.20 + 0.025 * np.sin(2.0 * w * t),
            0.02 * np.sin(w * t),
            -0.08 + 0.02 * np.sin(2.0 * w * t),
            0.015 * np.sin(w * t),
        ])
        pd_mask = np.ones(len(t), dtype=bool)
        pd_mask[0] = False
        pd_mask[-1] = False
        r_full = mo_phong_3_che_do(
            q_ref, t, gains=g_v2, lqr_gains=lqr_v2, but_xuong=pd_mask, bu_truoc=True, use_tau_lqg=False, luu_lich_su=True
        )
        lc_full = tu_mo_phong(r_full["LQG"], nhan="full")
        runs_c, _ = _mo_phong_theo_khoi("unit", q_ref, t, pd_mask, g_v2, lqr_v2, max_chunk_s=24.0, pad_s=1.0)
        lc_chunk = [r for r in runs_c if r["nhan"].endswith("LQG_v2_fw_BT")][0]
        diff = abs(lc_full["chi_so"]["TCP_load_RMS_mm"] - lc_chunk["chi_so"]["TCP_load_RMS_mm"])
        self.assertLess(diff, 0.005)

    def test_ket_qua_a3_12_bai_csv_va_hinh(self) -> None:
        csv_wide = RESULTS_DIR / "A3_so_sanh_12_bai.csv"
        csv_det = RESULTS_DIR / "A3_so_sanh_12_bai_chi_tiet.csv"
        meta_p = RESULTS_DIR / "A3_meta.json"
        png_12 = RESULTS_DIR / "A3_so_sanh_12_bai.png"
        png_b12 = RESULTS_DIR / "A3_vao_ra_B12.png"
        for p in (csv_wide, csv_det, meta_p, png_12, png_b12):
            self.assertTrue(p.is_file(), f"Thiếu đầu ra A3: {p}")

        with csv_wide.open("r", encoding="utf-8-sig", newline="") as fh:
            rows = list(csv.DictReader(fh))
        self.assertEqual(len(rows), 12)
        self.assertEqual([r["id"] for r in rows], [f"B{i}" for i in range(1, 13)])
        cols_6 = [
            "KHONG_TCP_RMS_mm",
            "LQR_v2_TCP_RMS_mm",
            "LQG_v2_fw_TCP_RMS_mm",
            "KHONG_BT_TCP_RMS_mm",
            "LQR_v2_BT_TCP_RMS_mm",
            "LQG_v2_fw_BT_TCP_RMS_mm",
        ]
        for r in rows:
            self.assertEqual(r["preflight_ok"], "True")
            self.assertIn("giả định", r["ghi_chu"].lower())
            for c in cols_6:
                val = float(r[c])
                self.assertTrue(np.isfinite(val) and val > 0.0)
            # Bù trước phải giảm rõ rệt sai số TCP tải trên cả 12 bài
            self.assertLess(float(r["KHONG_BT_TCP_RMS_mm"]), float(r["KHONG_TCP_RMS_mm"]))

        with csv_det.open("r", encoding="utf-8-sig", newline="") as fh:
            det_rows = list(csv.DictReader(fh))
        self.assertEqual(len(det_rows), 72)

    def test_cmd_va_huong_dan(self) -> None:
        cmd_p = TOOL_ROOT / "CHAY_TOOL_TICH_HOP.cmd"
        hd_p = TOOL_ROOT / "HUONG_DAN.md"
        self.assertTrue(cmd_p.is_file())
        self.assertTrue(hd_p.is_file())
        cmd_txt = cmd_p.read_text(encoding="utf-8")
        self.assertIn("OPENBLAS_NUM_THREADS=1", cmd_txt)
        self.assertIn("app.py", cmd_txt)

        hd_txt = hd_p.read_text(encoding="utf-8")
        for kw in ("APP_VERSION", "462", "460800", "ap_dung = 0", "ap_dung = 1", "bu_truoc", "KHÔNG dùng IMU"):
            self.assertIn(kw, hd_txt)

    def test_hau_to_v425_va_bang_v424_vs_v425(self) -> None:
        with self.assertRaises(ValueError):
            chay_12_bai_main(["--phien-ban", "V42.5"])

        csv_v25 = RESULTS_DIR / "A3_so_sanh_12_bai_V425.csv"
        csv_det_v25 = RESULTS_DIR / "A3_so_sanh_12_bai_chi_tiet_V425.csv"
        meta_v25 = RESULTS_DIR / "A3_meta_V425.json"
        png_12_v25 = RESULTS_DIR / "A3_so_sanh_12_bai_V425.png"
        png_b12_v25 = RESULTS_DIR / "A3_vao_ra_B12_V425.png"
        log_v25 = RESULTS_DIR / "A3_V425_log.txt"
        cmp_csv = RESULTS_DIR / "A3_V424_vs_V425.csv"

        for p in (csv_v25, csv_det_v25, meta_v25, png_12_v25, png_b12_v25, log_v25, cmp_csv):
            self.assertTrue(p.is_file(), f"Thiếu file A3 V42.5: {p}")

        for png_p in (png_12_v25, png_b12_v25):
            raw = png_p.read_bytes()
            self.assertGreater(len(raw), 10_000)
            self.assertTrue(raw.startswith(b"\x89PNG"))

        meta = json.loads(meta_v25.read_text(encoding="utf-8"))
        self.assertEqual(meta["phien_ban_xu_ly_anh_thuc_te"], "V42.5")
        self.assertEqual(meta["so_bai_da_chay"], 12)
        self.assertTrue(meta.get("dong_nhat_chunk_s"))
        self.assertEqual(len(meta.get("chunk_s_theo_bai", {})), 12)
        self.assertTrue(all(abs(float(v) - 60.0) < 1e-6 for v in meta["chunk_s_theo_bai"].values()))

        with csv_v25.open("r", encoding="utf-8-sig", newline="") as fh:
            rows_v25 = list(csv.DictReader(fh))
        self.assertEqual(len(rows_v25), 12)
        for r in rows_v25:
            self.assertEqual(r["preflight_ok"], "True")
            self.assertIn("chunk_s=60.0s", r["ghi_chu"])
            self.assertLess(float(r["KHONG_BT_TCP_RMS_mm"]), float(r["KHONG_TCP_RMS_mm"]))

        with csv_det_v25.open("r", encoding="utf-8-sig", newline="") as fh:
            det_v25 = list(csv.DictReader(fh))
        self.assertEqual(len(det_v25), 72)

        with cmp_csv.open("r", encoding="utf-8-sig", newline="") as fh:
            cmp_rows = list(csv.DictReader(fh))
        self.assertEqual(len(cmp_rows), 13)
        self.assertEqual(cmp_rows[-1]["id"], "TRUNG_BINH")
        for col in ("so_phan_V424", "so_phan_V425", "dt_us_V424", "dt_us_V425", "chunk_s_V424", "chunk_s_V425", "t_lap_lich_V424_s", "t_lap_lich_V425_s", "ghi_chu_so_sanh"):
            self.assertIn(col, cmp_rows[0])


if __name__ == "__main__":
    unittest.main()
