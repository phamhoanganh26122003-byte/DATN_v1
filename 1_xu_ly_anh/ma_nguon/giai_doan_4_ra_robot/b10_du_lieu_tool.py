"""BƯỚC 10: gộp nét, góc, độ ấn thành dữ liệu một chữ đúng dạng tool đọc, trong hướng của HỆ ROBOT.

VÀO   07_net_don_gian.json, 08_goc_but.csv, 09_luc_an.csv
RA    10_du_lieu_tool.npz    xy_read (mm: x sang phải, y xuống dưới), z_abs (mm, âm = ấn), rpy_deg (góc bút trong hệ robot), t_s, but_xuong, body_mask, diac_mask
      10_du_lieu_tool.json   hộp chữ, đường kẻ chân chữ, tỉ lệ u… và nguồn dữ liệu
      Lệnh `nap` của chay.py gộp file này của mọi chữ vào chu_hoan_thien.npz + .json của tool.

Đổi hệ:  X robot = Y giấy, Y robot = -X giấy, Z giữ nguyên (tool cộng thêm vị trí tờ giấy lúc ghép chữ).
Mũi bút: đi từ điểm mực dọc theo cán bút xuống đúng độ ấn, nên đổi góc thì điểm mực và độ ấn không đổi. Bút không xoắn quanh thân."""
from pathlib import Path
import numpy as np
from ma_nguon.dung_chung.chung import CO_CHU_MM, DAU, R_sang_rpy, can, chuan, dai, doc_csv, ghi_json, tool, phang_sang_R, ten_tep
from ma_nguon.giai_doan_3_don_gian.b08_don_gian_goc import phang_tu

NHAC_MM, TOC_DO = 12.0, 20.0
MANG = ("xy_read", "z_abs", "rpy_deg", "t_s", "but_xuong", "body_mask", "diac_mask")


def sang_robot(u: np.ndarray) -> np.ndarray:
    """Góc nghiêng phẳng hệ giấy → hệ robot (cùng phép xoay với tọa độ)."""
    return np.column_stack([u[:, 1], -u[:, 0]])


def mui_but(M: np.ndarray, z: np.ndarray, u: np.ndarray):
    """Điểm mực, cao độ mũi, góc nghiêng phẳng (hệ robot) → mũi bút (n,3) và ma trận quay."""
    R = phang_sang_R(u); a = R[:, :, 2]; p = np.column_stack([M, np.zeros(len(M))]) + a * (z / a[:, 2])[:, None]; p[:, 2] = z
    return p, R


def gop(d: Path, chu: str) -> dict:
    can(d, "07_net_don_gian.json"); G, A = doc_csv(can(d, "08_goc_but.csv")[0]), doc_csv(can(d, "09_luc_an.csv")[0])
    if len(G["net"]) != len(A["net"]):
        raise ValueError("Bước 8 và bước 9 chưa cùng một bản nét. Hãy chạy lại cả hai.")
    M = np.column_stack([G["y_mm"], -G["x_mm"]]); u = sang_robot(phang_tu(G["nghieng_do"], G["huong_do"])); z = -A["an_mm"]; o = []; truoc = None
    for k in range(1, int(G["net"].max()) + 1):
        i = np.flatnonzero(G["net"] == k); X = np.column_stack([M[i], z[i], u[i]])
        if truoc is None:
            o.append((np.column_stack([np.repeat(X[:1, :2], 3, 0), [1.6, 1.0, 0.4], np.repeat(X[:1, 3:], 3, 0)]), False))
        else:                                                       # nhấc bút sang nét sau: góc đổi dần theo quãng đường
            n = max(8, int(np.linalg.norm(X[0, :2] - truoc[:2]) / 3) + 6); f = np.linspace(0, 1, n + 2)[1:-1]; g = f ** 3 * (10 - 15 * f + 6 * f * f)
            Y = truoc + g[:, None] * (X[0] - truoc); Y[:, 2] = np.maximum(0.4, NHAC_MM * np.sin(np.pi * f) ** 0.7); o.append((Y, False))
        o.append((X, True)); truoc = X[-1]
    o.append((np.column_stack([np.repeat(truoc[None, :2], 3, 0), [0.4, 1.0, 1.6], np.repeat(truoc[None, 3:], 3, 0)]), False))
    X = np.vstack([a for a, _ in o]); pd = np.concatenate([np.full(len(a), b) for a, b in o]); p, R = mui_but(X[:, :2], X[:, 2], X[:, 3:])
    t = dai(p) / TOC_DO + 1e-3 * np.arange(len(p))
    return {"xy_read": np.column_stack([-p[:, 1], -p[:, 0]]), "z_abs": p[:, 2], "rpy_deg": R_sang_rpy(R), "t_s": t - t[0], "but_xuong": pd}


def chay(d: Path, chu: str) -> dict:
    chu = chuan(chu); e = gop(d, chu); la_dau = chu in DAU; cht, tl = tool("a_ghep_chu.chu_hoan_thien"), tool("a_ghep_chu.ti_le_chu_viet")
    m = {"tone_key": ten_tep(chu), "phien_ban": "V42.5"} if la_dau else {"token": chu, "phien_ban": "V42.5", "spec": tl._spec_ky_tu(chu), "b1_z_max_mm": None, "full_file_z_min_mm": round(float(e["z_abs"].min()), 3), "be_rong_net_chuan_mm": 1.2}
    h = cht._hop(e["xy_read"], e["but_xuong"], m, la_dau); G = doc_csv(d / "08_goc_but.csv")
    if not la_dau:
        e["body_mask"], e["diac_mask"] = h.pop("body_mask"), h.pop("diac_mask")
    m.update(h); co = np.isfinite(G["nghieng_video_do"]); a, b = (phang_sang_R(phang_tu(G[f"nghieng{x}_do"][co], G[f"huong{x}_do"][co]))[:, :, 2] for x in ("", "_video"))
    lech = np.degrees(np.arccos(np.clip((a * b).sum(1), -1, 1))) if co.any() else np.zeros(1)
    m["goc_sua_do"] = [round(float(lech.mean()), 2), round(float(lech.max()), 2)]; m["co_chu_mm"] = CO_CHU_MM
    np.savez_compressed(d / "10_du_lieu_tool.npz", **{k: e[k] for k in MANG if k in e}); ghi_json(d / "10_du_lieu_tool.json", m)
    return {"so_diem": len(e["t_s"]), "ti_le_o_tool": round(float(cht._ti_le_40({**e, **m}, la_dau)), 4)}


def doc(d: Path) -> dict:
    """Đọc lại dữ liệu một chữ, đúng dạng tool dùng trong RAM."""
    from ma_nguon.dung_chung.chung import doc_json
    with np.load(can(d, "10_du_lieu_tool.npz")[0]) as z:
        return {**doc_json(d / "10_du_lieu_tool.json"), **{k: z[k] for k in z.files}}


def nap_vao_tool(thu_muc: dict[str, Path]) -> Path:
    """Gộp dữ liệu các chữ vào file của tool. Chữ không có trong danh sách giữ nguyên bản đang dùng."""
    cht = tool("a_ghep_chu.chu_hoan_thien")
    return cht.thay_du_lieu({ten_tep(c) if c in DAU else c: doc(d) for c, d in thu_muc.items()})
