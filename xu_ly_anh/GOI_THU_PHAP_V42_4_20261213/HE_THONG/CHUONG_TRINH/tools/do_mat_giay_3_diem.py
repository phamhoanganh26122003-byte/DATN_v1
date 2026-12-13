# -*- coding: utf-8 -*-
"""V29 V5 — Công cụ đo mặt phẳng giấy 3 điểm (z(x, y) = a*x + b*y + c) cho R4.

Người vận hành đo tọa độ (x, y, z) thực tế khi đầu bút chạm mặt giấy tại 3 góc tờ A4,
rồi nhập vào công cụ này để ghi mặt phẳng z(x, y) vào configs/tool_config.json.
Không gửi lệnh xuống robot, không tự đoán số đo.
"""
from __future__ import annotations

import argparse
import json
import math
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, Sequence, Tuple

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
CFG_PATH = ROOT / "configs" / "tool_config.json"


def fit_paper_plane_3pts(
    p1: Sequence[float],
    p2: Sequence[float],
    p3: Sequence[float],
    sheet_center_xy: Tuple[float, float] = (400.0, 0.0),
    sheet_wh_mm: Tuple[float, float] = (297.0, 210.0),
) -> Dict[str, Any]:
    """Fit exact plane z(x, y) = a*x + b*y + c through 3 robot-frame measured touch points."""
    pts = np.asarray([p1, p2, p3], float)
    if pts.shape != (3, 3) or not np.isfinite(pts).all():
        raise ValueError("Cần đúng 3 điểm hữu hạn dạng (x, y, z) tính bằng mm.")
    M = np.column_stack([pts[:, 0], pts[:, 1], np.ones(3, float)])
    det = float(np.linalg.det(M))
    if abs(det) < 1e-3:
        raise ValueError("3 điểm đo bị thẳng hàng (hoặc trùng nhau) — không xác định được mặt phẳng giấy.")
    a, b, c = [float(v) for v in np.linalg.solve(M, pts[:, 2])]
    tilt_deg = math.degrees(math.atan(math.hypot(a, b)))
    if tilt_deg > 10.0:
        raise ValueError(f"Độ nghiêng mặt phẳng đo được quá lớn ({tilt_deg:.2f}° > 10°) — kiểm tra lại 3 điểm đo.")

    # Evaluate plane z at sheet center & 4 corners (robot X = short edge 210, robot Y = long edge 297 for landscape)
    cx, cy = float(sheet_center_xy[0]), float(sheet_center_xy[1])
    hx, hy = 0.5 * float(sheet_wh_mm[1]), 0.5 * float(sheet_wh_mm[0])
    corners = [(cx - hx, cy - hy), (cx - hx, cy + hy), (cx + hx, cy - hy), (cx + hx, cy + hy)]
    z_corners = [a * x + b * y + c for x, y in corners]
    z_center = a * cx + b * cy + c
    z_span = max(z_corners) - min(z_corners)
    return dict(
        enabled=True,
        status="MEASURED_3_POINTS",
        points_xyz_mm=[[round(float(v), 3) for v in row] for row in pts.tolist()],
        a=round(a, 8),
        b=round(b, 8),
        c=round(c, 4),
        z_at_center_mm=round(float(z_center), 3),
        tilt_deg=round(float(tilt_deg), 4),
        z_span_on_a4_mm=round(float(z_span), 3),
        measured_at=datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
    )


def save_paper_plane_to_config(
    p1: Sequence[float],
    p2: Sequence[float],
    p3: Sequence[float],
    note: str = "",
    cfg_path: Path = CFG_PATH,
) -> Dict[str, Any]:
    data = json.loads(cfg_path.read_text("utf-8-sig"))
    rob = data.setdefault("robot_d1_export", {})
    center = rob.get("letter_center_robot_mm", [400.0, 0.0])
    plane = fit_paper_plane_3pts(p1, p2, p3, sheet_center_xy=(float(center[0]), float(center[1])))
    plane["note"] = note or "Đo 3 góc mặt giấy thực tế trên robot"
    rob["paper_plane"] = plane
    rob["paper_z_robot_mm"] = plane["z_at_center_mm"]
    rob["placement_status"] = "MEASURED_PAPER_PLANE_3_POINTS"
    cfg_path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return plane


def _parse_pt(s: str) -> Tuple[float, float, float]:
    parts = [float(x.strip().replace(",", ".")) for x in s.replace(";", ",").split(",") if x.strip()]
    if len(parts) != 3:
        raise argparse.ArgumentTypeError(f"Điểm phải có 3 số x,y,z (mm), nhận: '{s}'")
    return (parts[0], parts[1], parts[2])


def main() -> None:
    p = argparse.ArgumentParser(description="Đo mặt phẳng giấy 3 điểm z(x,y) = a*x + b*y + c và ghi vào tool_config.json")
    p.add_argument("--p1", type=_parse_pt, required=True, help="Điểm góc 1 dạng x,y,z (mm), vd: 310,-130,0.2")
    p.add_argument("--p2", type=_parse_pt, required=True, help="Điểm góc 2 dạng x,y,z (mm), vd: 310,130,-0.4")
    p.add_argument("--p3", type=_parse_pt, required=True, help="Điểm góc 3 dạng x,y,z (mm), vd: 490,0,0.5")
    p.add_argument("--note", type=str, default="", help="Ghi chú phiên đo")
    p.add_argument("--config", type=Path, default=CFG_PATH, help="Đường dẫn tool_config.json")
    args = p.parse_args()
    res = save_paper_plane_to_config(args.p1, args.p2, args.p3, note=args.note, cfg_path=args.config)
    print("DA_GHI_MAT_PHANG_GIAY_3_DIEM:", json.dumps(res, ensure_ascii=False))


if __name__ == "__main__":
    main()
