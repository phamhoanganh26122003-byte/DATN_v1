"""Kênh LQR/LQG ↔ STM32 qua Bảng STM32 đầy đủ (realtime.py v461) + ghi / phân tích dữ liệu robot thật. C29, 21/12/2026.

Người dùng 21/12: "đồng nhất code bên tool điều khiển và code LQR/LQG lúc nhúng xuống STM32; sau khi nhúng có thể điều
khiển giảm rung cánh tay, lấy dữ liệu về, và điều khiển cánh tay trên giao diện tool sau khi kết nối COM."

Thiết kế (một cổng COM, một chủ = Bảng STM32 v461 đã chạy robot thật ổn định):
- Bảng realtime.py giữ cổng COM, ARM/HOME/chạy tay/chạy quỹ đạo (luồng go-back-N đã kiểm của nó, KHÔNG viết lại).
- Tool cắm một BỘ CHẠM (`BoCham`) vào trước bộ giải mã của bảng: nhặt khung 0x96 (trạng thái LQR/LQG), 0x97 (dữ liệu
  1 kHz, firmware v463 C29) và ACK/NACK của lệnh tool gửi; các khung còn lại đi nguyên vẹn sang bảng (bảng không thấy
  khung lạ, không tăng đếm lỗi). Đồng thời chép STATUS của bảng (encoder/lệnh 100 Hz) vào file ghi.
- Tool gửi 0x30 [chế độ, apply, 1 = bật khung 0x97] và 0x31 qua `link.send` của bảng.
- Mã thiết kế: firmware gửi LQGRK_DESIGN_ID trong mỗi khung 0x97; tool tính lại từ header
  `4_stm32/firmware_stm32_khu_gon/Core/Inc/lqg_rung_khau_v461.h` (cùng file đã build ảnh nạp) → báo KHỚP / KHÔNG KHỚP.

Khung 0x97 (120 byte, little-endian): [0..3] tick mẫu đầu u32 · [4] chế độ · [5] apply · [6] số mẫu n (=7) ·
[7] cờ (b0 mất mẫu, b1 đang phát PVT, b2 vòng kín đã ngắt, b3 LQR mô hình) · [8..11] mã thiết kế u32 ·
[12..95] e i16 [n][6] (bước động cơ; sai số encoder − xung tham chiếu, 1 kHz) · [96..107] xung giữ i16×6 ·
[108..119] rung khâu ước lượng i16×6 (µrad).
Không mở cổng COM ở đây; không nới ngưỡng an toàn nào (apply=1 chỉ khi firmware báo cho phép vòng kín, 0x96 cờ b4).
"""
from __future__ import annotations

import json
import struct
import threading
import time
from pathlib import Path
from collections import deque
from typing import Any, Callable, Deque, Dict, List, Optional, Sequence, Tuple

import numpy as np

from ..dung_chung.duong_dan import FIRMWARE

TOOL_ROOT = Path(__file__).resolve().parents[2]
HEADER_LQG = FIRMWARE / "Core" / "Inc" / "lqg_rung_khau_v461.h"  # C33: firmware o goc repo
THU_MUC_LOG = TOOL_ROOT / "ket_qua" / "robot_that"

SOF = b"\xA5\x5A"
ROBOT_STATUS, ROBOT_ACK, ROBOT_NACK = 6, 7, 8
ROBOT_GET_DISCONNECT_POSE, ROBOT_DISCONNECT_POSE = 0x2D, 0x95   # C48: góc STM32 tự lưu lúc mất liên lạc
ROBOT_CTRL_MODE, ROBOT_CTRL_STATUS, ROBOT_CTRL_STATUS_REPLY, ROBOT_CTRL_TLM = 0x30, 0x31, 0x96, 0x97
TLM_LEN = 120
TLM_N = 7
TEN_CHE_DO = {0: "KHÔNG", 1: "LQR", 2: "LQG v461 cũ", 3: "LQG cũ", 4: "LQG"}      # 3: bản trước 26/12; 4: LQR nhìn trước cả bài + Kalman
FS_TLM = 1000.0
DAI_RUNG_HZ = (5.0, 40.0)
DO_MOI_MRAD = 180.0 / np.pi / 1e3          # C74 (25/12): mọi biểu đồ và bảng góc hiện bằng độ; khóa *_mrad trong kết quả giữ nguyên để đọc lại file cũ


# ---------------------------------------------------------------- khung
def crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE (đa thức 0x1021, đầu 0xFFFF) — như robot_crc16 của firmware."""
    c = 0xFFFF
    for b in data:
        c ^= b << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
    return c


def dong_khung(kind: int, seq: int, payload: bytes = b"") -> bytes:
    body = bytes([kind & 0xFF, seq & 0xFF, len(payload) & 0xFF, (len(payload) >> 8) & 0xFF]) + bytes(payload)
    c = crc16(body)
    return SOF + body + bytes([c & 0xFF, c >> 8])


def _tu_tat(T: List[Dict[str, Any]]) -> Dict[str, Any]:
    """LQG có tự tắt trong lúc chạy không, và ở khớp nào. Cờ b4 của khung 0x97 còn bật cả khi chỉ bộ canh cũ (C53) thấy rung mạnh, thường là khớp 4 lúc quay nhanh;
    từ C106 bộ canh đó không còn điều khiển xung bù. Vì vậy với C106 trở đi chỉ tính là tắt khi xung bù của một khớp về 0 và nằm im tới hết bài."""
    P = [r for r in T if r["dang_phat"]]; i = next((k for k, r in enumerate(P) if r.get("da_ve_lqr")), None)
    if i is None:
        return {"ve_lqr": False, "khop_cat": []}
    if not any(3012 <= r["rung_urad"][5] <= 3999 and r["mode"] == 4 for r in P):
        return {"ve_lqr": True, "khop_cat": []}
    h = np.asarray([r["hold"][:5] for r in P[i + 45:]], float)          # bỏ 0,3 s kéo về 0
    cat = [j + 1 for j in range(5) if len(h) > 140 and not h[:, j].any()]
    return {"ve_lqr": bool(cat), "khop_cat": cat}


def giai_ma_0x97(p: bytes) -> Dict[str, Any]:
    if len(p) != TLM_LEN:
        raise ValueError(f"khung 0x97 dài {len(p)} (cần {TLM_LEN})")
    tick, mode, apply, n, co, ma = struct.unpack_from("<IBBBBI", p, 0)
    if n != TLM_N:
        raise ValueError(f"khung 0x97 có {n} mẫu (cần {TLM_N})")
    e = np.frombuffer(p, dtype="<i2", count=6 * n, offset=12).reshape(n, 6).astype(int).tolist()
    hold = list(struct.unpack_from("<6h", p, 96))
    rung = list(struct.unpack_from("<6h", p, 108))
    return {"tick": tick, "mode": mode, "apply": apply, "n": n, "co": co, "mat_mau": bool(co & 1), "dang_phat": bool(co & 2),
            "da_ngat": bool(co & 4), "da_ve_lqr": bool(co & 16), "ma_thiet_ke": ma, "e": e, "hold": hold, "rung_urad": rung}


TEN_BAN_LQG = {3028: "C116, 6 khớp", 3027: "C115, 6 khớp", 3026: "C114, 6 khớp", 3025: "C113, 6 khớp", 3024: "C112, 6 khớp", 3023: "C111, 6 khớp", 3022: "C110, 6 khớp", 3021: "C109, 6 khớp", 3020: "C108, 6 khớp", 3013: "C107, 6 khớp", 3012: "C106, khớp 1 đến 5", 2912: "C105, khớp 2 và 4"}
SO_HIEU_LQG, SO_HIEU_C115, SO_HIEU_C114, SO_HIEU_C113, SO_HIEU_C112, SO_HIEU_C111, SO_HIEU_C110, SO_HIEU_C109, SO_HIEU_C108, SO_HIEU_C107, SO_HIEU_C106, SO_HIEU_C105 = 3028, 3027, 3026, 3025, 3024, 3023, 3022, 3021, 3020, 3013, 3012, 2912      # LQGL_SO_HIEU trong lqg_phan_lech_v461.h: STM32 báo ở ô rung khớp 6 của khung 0x97 khi bộ LQG phần lệch đang chạy


def dong_goi_0x97(tick, mode, apply, e, hold=(0,) * 6, rung_urad=(0,) * 6, co=0, ma=0) -> bytes:
    """Đóng gói như firmware (dùng cho kiểm thử và giả lập)."""
    e = np.asarray(e, dtype=np.int64).reshape(TLM_N, 6)
    p = struct.pack("<IBBBBI", tick & 0xFFFFFFFF, mode, apply, TLM_N, co, ma & 0xFFFFFFFF)
    p += np.clip(e, -32768, 32767).astype("<i2").tobytes()
    p += struct.pack("<6h", *[int(max(-32768, min(32767, v))) for v in hold])
    p += struct.pack("<6h", *[int(max(-32768, min(32767, v))) for v in rung_urad])
    assert len(p) == TLM_LEN
    return p


def ma_thiet_ke_tool(header: Path = HEADER_LQG) -> Dict[str, Any]:
    """Mã thiết kế của bộ hệ số trong header (đã build vào ảnh nạp). ok=False nếu header tự mâu thuẫn."""
    from ..d_lqr_lqg.xuat_lqg_rung_khau import ma_thiet_ke_header
    try:
        khai, tinh = ma_thiet_ke_header(header)
    except OSError as exc:
        return {"ok": False, "ma": None, "ly_do": f"không đọc được {header}: {exc}"}
    if khai is None:
        return {"ok": False, "ma": tinh, "ly_do": "header chưa có LQGRK_DESIGN_ID (bản trước C29)"}
    if khai != tinh:
        return {"ok": False, "ma": khai, "ly_do": f"header bị sửa tay: khai 0x{khai:08X} ≠ tính 0x{tinh:08X}"}
    return {"ok": True, "ma": khai, "ly_do": ""}


# ---------------------------------------------------------------- bộ chạm
class BoCham:
    """Tách khung từ luồng byte. Khung 0x96/0x97 và ACK/NACK của lệnh tool bị GIỮ LẠI (gọi `nhan`), mọi byte khác đi tiếp
    nguyên thứ tự sang bộ giải mã của bảng (`feed` trả bytes cho bảng). Khung STATUS được chép (không giữ lại)."""

    MAX_BANG = 128   # bộ giải mã v461 từ chối tải > 128

    def __init__(self, nhan: Callable[[int, int, bytes], None], seq_cua_tool: Callable[[int, int], bool]) -> None:
        self._buf = bytearray()
        self._nhan = nhan
        self._seq_cua_tool = seq_cua_tool
        self.so_khung_giu = 0
        self.so_loi_crc = 0

    def xoa(self) -> None:
        self._buf.clear()

    def feed(self, chunk: bytes) -> bytes:
        b = self._buf
        b.extend(chunk)
        out = bytearray()
        i, n = 0, len(b)
        while i < n:
            pos = b.find(SOF, i)
            if pos < 0:
                k = n - 1 if b[n - 1] == 0xA5 else n
                out += b[i:k]
                i = k
                break
            out += b[i:pos]
            i = pos
            if n - pos < 6:
                break
            kind = b[pos + 2]
            sz = b[pos + 4] | (b[pos + 5] << 8)
            tool_kind = kind in (ROBOT_CTRL_STATUS_REPLY, ROBOT_CTRL_TLM)
            if sz > (255 if tool_kind else self.MAX_BANG):
                out += b[pos:pos + 1]
                i = pos + 1
                continue
            tot = 8 + sz
            if n - pos < tot:
                break
            fr = bytes(b[pos:pos + tot])
            ok = crc16(fr[2:6 + sz]) == (fr[6 + sz] | (fr[7 + sz] << 8))
            if not ok:
                if tool_kind:
                    self.so_loi_crc += 1
                out += b[pos:pos + 1]
                i = pos + 1
                continue
            seq, payload = fr[3], fr[6:6 + sz]
            giu = tool_kind or (kind in (ROBOT_ACK, ROBOT_NACK, ROBOT_DISCONNECT_POSE) and self._seq_cua_tool(kind, seq))
            try:
                if giu or kind == ROBOT_STATUS:
                    self._nhan(kind, seq, payload)
            except Exception:
                pass
            if giu:
                self.so_khung_giu += 1
            else:
                out += fr
            i = pos + tot
        del b[:i]
        return bytes(out)


def tao_lop_bo_giai_ma(base_cls: type, bo_cham_cua: Callable[[], Optional[BoCham]]) -> type:
    """Lớp con của Decoder/StreamUnpacker v461: trước khi giải mã, cho byte đi qua bộ chạm của tool (nếu đang gắn)."""

    class BoGiaiMaCoCham(base_cls):  # type: ignore[misc, valid-type]
        def feed(self, chunk, *, final=False):  # noqa: D401
            bc = bo_cham_cua()
            if bc is not None and chunk:
                chunk = bc.feed(bytes(chunk))
            return super().feed(chunk, final=final)

        def reset(self):
            bc = bo_cham_cua()
            if bc is not None:
                bc.xoa()
            return super().reset()

        def reconnect_reset(self, *a, **k):
            bc = bo_cham_cua()
            if bc is not None:
                bc.xoa()
            return super().reconnect_reset(*a, **k)

    BoGiaiMaCoCham.__name__ = getattr(base_cls, "__name__", "Decoder")
    return BoGiaiMaCoCham


# ---------------------------------------------------------------- kênh LQR/LQG
class KenhLqg:
    """Trạng thái + lệnh LQR/LQG của tool trên cổng COM do Bảng STM32 giữ."""

    def __init__(self, gui: Callable[[int, bytes], Optional[int]], *, parse_status: Optional[Callable] = None) -> None:
        self._gui = gui
        self._parse_status = parse_status
        self._lock = threading.RLock()
        self._cho: Dict[int, Dict[str, Any]] = {}   # seq -> {kind, t, kq}
        self.bo_cham = BoCham(self._nhan, self._la_seq_cua_tool)
        self.trang_thai_96: Optional[Dict[str, Any]] = None
        self.tlm_cuoi: Optional[Dict[str, Any]] = None
        self.so_khung_tlm = 0
        self.so_mau_mat = 0
        self.t_tlm_dau: Optional[float] = None
        self.ma_fw: Optional[int] = None
        self.ma_tool = ma_thiet_ke_tool()
        self.co_tlm: Optional[bool] = None   # None = chưa biết; False = firmware cũ không nhận byte 3
        self._ghi: Optional["GhiDuLieu"] = None
        self._status_tho: Optional[bytes] = None
        self._status_dem = 0
        self._dem: Deque[Tuple[float, Dict[str, Any]]] = deque(maxlen=90)   # ~0,6 s khung 0x97 ngay trước khi ghi
        self._10s: Deque[Dict[str, Any]] = deque(maxlen=1430)              # 10 s khung 0x97 cho tab Điều khiển LQR, chỉ nằm trong RAM

    # -- nhận (luồng đọc của bảng) --
    def _la_seq_cua_tool(self, kind: int, seq: int) -> bool:
        with self._lock:
            return int(seq) in self._cho

    def _nhan(self, kind: int, seq: int, payload: bytes) -> None:
        t = time.monotonic()
        rec: Optional[Dict[str, Any]] = None
        if kind == ROBOT_CTRL_TLM:
            d = giai_ma_0x97(payload)
            with self._lock:
                self.tlm_cuoi = d
                self._10s.append(d)
                self.so_khung_tlm += 1
                self.so_mau_mat += int(d["mat_mau"])
                self.ma_fw = d["ma_thiet_ke"]
                if self.t_tlm_dau is None:
                    self.t_tlm_dau = t
            rec = {"loai": "tlm", **d}
        elif kind == ROBOT_CTRL_STATUS_REPLY:
            from .stm32_link import decode_ctrl_status_v461
            d = decode_ctrl_status_v461(payload)
            with self._lock:
                self.trang_thai_96 = d
                for s, c in self._cho.items():
                    if c["kind"] == ROBOT_CTRL_STATUS and c.get("kq") is None:
                        c["kq"] = ("0x96", d)
            rec = {"loai": "ctrl_status", **{k: v for k, v in d.items() if k != "type"}}
        elif kind in (ROBOT_ACK, ROBOT_NACK):
            with self._lock:
                c = self._cho.get(int(seq))
                if c is not None:
                    c["kq"] = ("ack", 0) if kind == ROBOT_ACK else ("nack", payload[0] if payload else 0)
            rec = {"loai": "ack" if kind == ROBOT_ACK else "nack", "seq": int(seq), "ly_do": payload[0] if payload else 0}
        elif kind == ROBOT_DISCONNECT_POSE:
            v = struct.unpack("<B6i6i", payload)
            with self._lock:
                c = self._cho.get(int(seq))
                if c is not None:
                    c["kq"] = ("0x95", {"hop_le": bool(v[0]), "buoc": v[1:7], "encoder": v[7:13]})
            return
        elif kind == ROBOT_STATUS:
            self._status_tho, self._status_dem = bytes(payload), self._status_dem + 1
            if self._ghi is None or self._parse_status is None:
                return
            st = self._parse_status(payload)
            rec = {"loai": "status", "uptime_ms": st["uptime_ms"], "encoder": list(st["encoder"]),
                   "commanded": list(st["commanded"]), "queued": st["queued"], "flags": st["flags"], "faults": st["faults"]}
        g = self._ghi
        if g is not None and rec is not None:
            g.ghi(t, rec)
        elif rec is not None and kind == ROBOT_CTRL_TLM:
            self._dem.append((t, rec))

    # -- gửi (luồng giao diện) --
    def _gui_cho(self, kind: int, payload: bytes, cho_s: float) -> Any:
        seq = self._gui(kind, payload)
        if seq is None:
            raise ConnectionError("Bảng STM32 chưa kết nối COM")
        with self._lock:
            self._cho[int(seq)] = {"kind": kind, "t": time.monotonic(), "kq": None}
        t_het = time.monotonic() + cho_s
        try:
            while time.monotonic() < t_het:
                with self._lock:
                    kq = self._cho[int(seq)]["kq"]
                if kq is not None:
                    return kq
                time.sleep(0.005)
            return ("het_gio", None)
        finally:
            with self._lock:
                self._cho.pop(int(seq), None)

    def gui_che_do(self, mode: int, ap_dung: int = 0, *, du_lieu: bool = True, cho_phep_ap_dung: bool = False,
                   cho_s: float = 0.6) -> Dict[str, Any]:
        mode, ap_dung = int(mode), int(ap_dung)
        if mode not in (0, 1, 3, 4) or ap_dung not in (0, 1):
            raise ValueError("Chế độ phải là 0 KHÔNG, 1 LQR, 4 LQG hoặc 3 LQG cũ; apply 0/1")
        if ap_dung and (mode == 0 or not cho_phep_ap_dung):
            raise ValueError("apply=1 (vòng kín) chỉ khi firmware báo cho phép vòng kín (đọc 0x96 trước) và chế độ ≠ 0")
        payload = bytes([mode, ap_dung, 1]) if du_lieu and self.co_tlm is not False else bytes([mode, ap_dung])
        kq = self._gui_cho(ROBOT_CTRL_MODE, payload, cho_s)
        if kq[0] == "nack" and len(payload) == 3 and kq[1] == 2:
            self.co_tlm = False   # firmware trước C29: không nhận byte 3 -> gửi lại 2 byte
            payload = bytes([mode, ap_dung])
            kq = self._gui_cho(ROBOT_CTRL_MODE, payload, cho_s)
        elif kq[0] == "ack" and len(payload) == 3:
            self.co_tlm = True
        with self._lock:
            self.so_khung_tlm = 0
            self.so_mau_mat = 0
            self.t_tlm_dau = None
        if self._ghi is not None:
            self._ghi.ghi(time.monotonic(), {"loai": "dat_che_do", "mode": mode, "apply": ap_dung, "du_lieu": len(payload) == 3,
                                              "kq": kq[0], "ly_do": kq[1]})
        return {"kq": kq[0], "ly_do": kq[1], "mode": mode, "apply": ap_dung, "du_lieu_1khz": len(payload) == 3 and kq[0] == "ack"}

    def doc_trang_thai(self, cho_s: float = 0.5) -> Optional[Dict[str, Any]]:
        kq = self._gui_cho(ROBOT_CTRL_STATUS, b"", cho_s)
        return kq[1] if kq[0] == "0x96" else None

    def doc_goc_mat_ket_noi(self, cho_s: float = 0.6) -> Optional[Dict[str, Any]]:
        """Xung STEP/encoder mà STM32 lưu đúng lúc mất liên lạc với máy tính (chỉ đọc)."""
        kq = self._gui_cho(ROBOT_GET_DISCONNECT_POSE, b"", cho_s)
        return kq[1] if kq[0] == "0x95" else None

    def doc_status_moi(self, cho_s: float = 0.4) -> Optional[Dict[str, Any]]:
        """Đợi một khung STATUS mới rồi giải mã."""
        if self._parse_status is None:
            return None
        dem, het = self._status_dem, time.monotonic() + cho_s
        while self._status_dem == dem:
            if time.monotonic() > het:
                return None
            time.sleep(0.005)
        return self._parse_status(self._status_tho)

    # -- ghi --
    def bat_dau_ghi(self, path: Optional[Path] = None, *, nhan: str = "", meta: Optional[Dict[str, Any]] = None) -> Path:
        self.dung_ghi()
        if path is None:
            THU_MUC_LOG.mkdir(parents=True, exist_ok=True)
            path = THU_MUC_LOG / f"robot_{time.strftime('%Y%m%d_%H%M%S')}_{nhan or 'chay'}.jsonl"
        g = GhiDuLieu(Path(path), {"nhan": nhan, "ma_tool": self.ma_tool.get("ma"), **(meta or {})})
        dem = list(self._dem)                   # tool phát hiện robot chạy trễ tới 0,3 s → chép lại đoạn đầu
        for t, rec in dem:
            if (rec["mode"], rec["apply"]) == (dem[-1][1]["mode"], dem[-1][1]["apply"]):
                g.ghi(t, rec)
        self._dem.clear()
        self._ghi = g
        return Path(path)

    def dung_ghi(self) -> Optional[Path]:
        g, self._ghi = self._ghi, None
        if g is None:
            return None
        g.dong()
        return g.path

    @property
    def dang_ghi(self) -> bool:
        return self._ghi is not None

    def gan_day(self) -> List[Dict[str, Any]]:
        with self._lock:
            return list(self._10s)

    def tom_tat(self) -> Dict[str, Any]:
        with self._lock:
            dt = (time.monotonic() - self.t_tlm_dau) if self.t_tlm_dau else 0.0
            ma_t = self.ma_tool.get("ma")
            return {"khung_tlm": self.so_khung_tlm, "mau_moi_s": (self.so_khung_tlm * TLM_N / dt) if dt > 0.5 else 0.0,
                    "mat_mau": self.so_mau_mat, "ma_fw": self.ma_fw, "ma_tool": ma_t,
                    "khop_ma": (self.ma_fw == ma_t) if (self.ma_fw is not None and ma_t is not None) else None,
                    "tlm_cuoi": self.tlm_cuoi, "trang_thai_96": self.trang_thai_96, "co_tlm": self.co_tlm,
                    "khung_giu": self.bo_cham.so_khung_giu, "loi_crc": self.bo_cham.so_loi_crc}


class GhiDuLieu:
    """Ghi JSON Lines an toàn luồng: dòng đầu là meta, mỗi dòng sau {t, loai, ...}.
    `ghi` chỉ cho vào hàng chờ, một luồng riêng mới viết ra đĩa: đĩa chậm hay phần mềm diệt virus quét file cũng không giữ chân luồng nhận dữ liệu của robot."""

    def __init__(self, path: Path, meta: Dict[str, Any]) -> None:
        self.path = path
        path.parent.mkdir(parents=True, exist_ok=True)
        self._f = path.open("w", encoding="utf-8")
        self._lock = threading.Lock()
        self._t0 = time.monotonic()
        self._f.write(json.dumps({"loai": "meta", "bat_dau": time.strftime("%Y-%m-%d %H:%M:%S"), **meta}, ensure_ascii=False) + "\n")
        self._hang: Deque[Tuple[float, Dict[str, Any]]] = deque()
        self._thoi = threading.Event()
        self._luong = threading.Thread(target=self._viet_dan, daemon=True, name="ghi_log_robot")
        self._luong.start()

    def ghi(self, t: float, rec: Dict[str, Any]) -> None:
        if not self._thoi.is_set():
            self._hang.append((t, rec))

    def _viet(self) -> None:
        with self._lock:
            while self._hang and not self._f.closed:
                t, rec = self._hang.popleft()
                self._f.write(json.dumps({"t": round(t - self._t0, 4), **rec}, ensure_ascii=False) + "\n")

    def _viet_dan(self) -> None:
        while not self._thoi.wait(0.25):
            try:
                self._viet()
            except (OSError, ValueError):
                return

    def dong(self) -> None:
        self._thoi.set()
        self._luong.join(timeout=5.0)
        self._viet()
        with self._lock:
            if not self._f.closed:
                self._f.close()


# ---------------------------------------------------------------- phân tích
def doc_log(path: Path) -> Dict[str, Any]:
    meta: Dict[str, Any] = {}
    tlm: List[Dict[str, Any]] = []
    st: List[Dict[str, Any]] = []
    che_do: List[Dict[str, Any]] = []
    with Path(path).open(encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            r = json.loads(line)
            lo = r.get("loai")
            if lo == "meta":
                meta = r
            elif lo == "tlm":
                tlm.append(r)
            elif lo == "status":
                st.append(r)
            elif lo == "dat_che_do":
                che_do.append(r)
    return {"meta": meta, "tlm": tlm, "status": st, "che_do": che_do}


def _bandpass(x: np.ndarray, fs: float) -> np.ndarray:
    from scipy.signal import butter, sosfiltfilt
    hi = min(DAI_RUNG_HZ[1], 0.45 * fs)
    sos = butter(4, [DAI_RUNG_HZ[0], hi], "bandpass", fs=fs, output="sos")
    if len(x) < 64:
        return np.zeros_like(x)
    return sosfiltfilt(sos, x, axis=0)


LECH_HONG_BUOC = (325, 941, 1323, 554, 371, 65)   # C43: = CTRL_INJ_ERR_TRIP của firmware; vượt mức này encoder không còn theo lệnh
NHAY_MOC_BUOC = 100       # 1 ms: robot nhanh nhất ~56 bước (13,9 vòng/s × 4000)


def _cho_lay_lai_moc(e: np.ndarray) -> np.ndarray:
    """C75 (25/12): STM32 lấy lại mốc thì sai số của CẢ 6 khớp về 0 cùng một mẫu. Bản trước coi mọi bước nhảy trên 100 xung là lấy lại mốc
    nên xóa mất cả lần khớp trượt thật (khớp 2 tụt 24/12 16:36–16:39). Nhảy mà không về 0 là số đo thật: giữ nguyên."""
    return np.flatnonzero((np.abs(np.diff(e, axis=0)).max(axis=1) > NHAY_MOC_BUOC) & (np.abs(e[1:]).max(axis=1) <= 5))


def _bo_nhay_moc(e: np.ndarray, dq: np.ndarray) -> np.ndarray:
    """C41: STM32 lấy lại mốc giữa file (Gửi chế độ, STOP) làm sai số nhảy một nấc, không phải rung → nối liền lại."""
    d = np.diff(e, axis=0)
    d[_cho_lay_lai_moc(e)] = 0.0
    x = np.vstack([np.zeros((1, e.shape[1])), np.cumsum(d, axis=0)])
    return (x - np.median(x[:min(len(x), 200)], axis=0)) * dq[None, :]


def _rms(x: np.ndarray) -> np.ndarray:
    return np.sqrt(np.mean(np.square(x), axis=0))


def _doan_lien(T: List[Dict[str, Any]]) -> Dict[str, Any]:
    """C59: nối các khung 0x97 thành MỘT đoạn 1 kHz liên tục.
    Lúc bấm chạy, STM32 đặt bộ đếm tick về 0. Bản cũ xếp mọi mẫu theo tick nên phần chờ (tick 70 000) bị nối vào SAU bài viết: trục thời gian
    dài 70 s và có vạch giả. Nay cắt tại chỗ tick lùi, lấy đoạn có bài viết. Mẫu thiếu thì giữ giá trị liền trước và đếm lại."""
    dau = [0] + [i for i in range(1, len(T)) if T[i]["tick"] < T[i - 1]["tick"]] + [len(T)]
    a, b = max(((dau[k], dau[k + 1]) for k in range(len(dau) - 1)), key=lambda ab: (sum(r["n"] for r in T[ab[0]:ab[1]] if r["dang_phat"]), ab[1] - ab[0]))
    T = T[a:b]
    tick = np.concatenate([np.arange(r["tick"], r["tick"] + r["n"]) for r in T])
    e = np.concatenate([np.asarray(r["e"], float) for r in T])
    chay = np.concatenate([np.full(r["n"], bool(r["dang_phat"])) for r in T])
    du = np.arange(tick[0], tick[-1] + 1)
    k = np.searchsorted(tick, du, side="right") - 1
    return {"T": T, "tick": du, "e": e[k], "chay": chay[k], "thieu": int(len(du) - len(np.unique(tick))),
            "dut": int(np.sum(np.diff(tick) != 1)), "lech_dong_ho": float(min(r["t"] - r["tick"] / FS_TLM for r in T)) if all("t" in r for r in T) else None}


def _goc_mong_muon(st: List[Dict[str, Any]], doan: Dict[str, Any], dq: np.ndarray) -> Optional[np.ndarray]:
    """Góc mong muốn (rad) tại từng mẫu 1 kHz, nội suy từ số xung lệnh trong STATUS. None nếu file không có STATUS.
    C60: số xung trong STATUS đã gồm xung bù (kiểm trên log 24/12: encoder − lệnh = e − bù, hệ số 0,99 ± 0,01 ở K2, K3) nên phải trừ phần bù."""
    if len(st) < 20 or doan["lech_dong_ho"] is None or not all("uptime_ms" in s and "t" in s for s in st):
        return None
    up = np.asarray([s["uptime_ms"] for s in st], float) / 1e3
    t = up + min(s["t"] - u for s, u in zip(st, up)) - doan["lech_dong_ho"]          # đồng hồ STM32 → đồng hồ PC → tick
    x = np.asarray([s["commanded"] for s in st], float)
    T = doan["T"]
    tb, bu = np.asarray([r["tick"] for r in T], float) / FS_TLM, np.asarray([np.asarray(r["hold"], float) * bool(r["apply"]) for r in T])
    x = x - np.stack([np.interp(t, tb, bu[:, j]) for j in range(6)], axis=1)
    g = np.r_[True, np.diff(t) > 0]
    tm = doan["tick"] / FS_TLM
    return np.stack([np.interp(tm, t[g], x[g, j]) for j in range(6)], axis=1) * dq


def _jacobian_dau_but(q: np.ndarray, h: float = 1e-6, d_mm: Optional[Sequence[float]] = None) -> np.ndarray:
    """J (N,3,6), mm/rad = µm/mrad: đạo hàm vị trí đầu bút theo từng góc khớp."""
    from ..dung_chung.chuan_he_truc import fk_dau_but
    J = np.empty((len(q), 3, 6))
    for j in range(6):
        d = np.zeros(6); d[j] = h
        J[:, :, j] = (fk_dau_but(q + d, d_mm=d_mm)[1] - fk_dau_but(q - d, d_mm=d_mm)[1]) / (2 * h)
    return J


def phan_tich_log(path: Path, dq_step: Optional[Sequence[float]] = None) -> Dict[str, Any]:
    """Chỉ số rung từ dữ liệu robot thật.
    Ưu tiên khung 0x97 (1 kHz): e (bước) → rad qua DQ_STEP, lọc 5–40 Hz, RMS khi đang phát quỹ đạo.
    Firmware cũ (không 0x97): dùng STATUS ~100 Hz (encoder − lệnh), lọc 5–40 Hz (độ tin cậy thấp hơn)."""
    if dq_step is None:
        from ..d_lqr_lqg.gains import DEFAULT_LQG_V461_HEADER, doc_he_so
        dq_step = doc_he_so(DEFAULT_LQG_V461_HEADER)["DQ_STEP"]
    dq = np.asarray(dq_step, float)
    L = doc_log(path)
    kq: Dict[str, Any] = {"file": str(path), "nhan": L["meta"].get("nhan", ""), "ma_tool": L["meta"].get("ma_tool"),
                          "kieu": L["meta"].get("kieu", "quy_dao")}
    if L["tlm"]:
        modes = sorted({int(r["mode"]) for r in L["tlm"]})
        doan = _doan_lien(L["tlm"])
        T, ticks, e, chay = doan["T"], doan["tick"], doan["e"], doan["chay"]
        rung = np.asarray([r["rung_urad"] for r in T], float) * 1e-6
        lqg_moi = next((x for x in TEN_BAN_LQG if 4 in modes and float(np.mean(np.abs(rung[:, 5] * 1e6 - x) < 0.5)) > 0.5), None)
        if lqg_moi:                                               # C105 trở đi: bộ LQG phần lệch mượn các ô này để báo số hiệu của nó, không phải rung khâu
            rung = np.zeros_like(rung)
        q = e * dq[None, :]
        q = q - np.median(q[:min(len(q), 200)], axis=0)
        moc = len(e) > 1 and len(_cho_lay_lai_moc(e)) > 0
        q = _bo_nhay_moc(e, dq) if moc else q
        f = _bandpass(q, FS_TLM)
        m = chay if chay.sum() > 200 else np.ones(len(chay), bool)
        rms = _rms(f[m]) if m.any() else np.zeros(6)
        v = np.gradient(f, 1.0 / FS_TLM, axis=0)                  # vận tốc rung = đạo hàm góc rung ĐÃ lọc; ở 40 Hz sai phân giữa chỉ hụt 1 %
        q_mm = _goc_mong_muon(L["status"], doan, dq)
        if q_mm is not None:
            d_mm = (134.0, 0.0, 0.0, 373.0, 0.0, float(L["meta"].get("d6_mm", 258.0)))      # chiều dài bút của chính lần chạy đó; log cũ không ghi thì là 258
            J = _jacobian_dau_but(q_mm, d_mm=d_mm)
            dp = np.einsum("nij,nj->ni", J, f) * 1e3              # µm: δp = J(q)·δq
            from ..dung_chung.chuan_he_truc import fk_dau_but
            cao = fk_dau_but(q_mm, d_mm=d_mm)[1][:, 2]
            viet = m & (cao < cao[m].min() + 10.0)                # lúc bút ở sát giấy (thấp hơn điểm thấp nhất + 10 mm)
            kq.update(d6_mm=d_mm[5], rung_dau_but_um=float(np.sqrt(np.mean(np.sum(dp[m] ** 2, axis=1)))),
                      rung_dau_but_viet_um=float(np.sqrt(np.mean(np.sum(dp[viet] ** 2, axis=1)))), _viet=viet,
                      dau_but_tung_khop_um=(np.sqrt(np.mean(np.sum((J * f[:, None, :])[m] ** 2, axis=1), axis=0)) * 1e3).tolist(),
                      _dp=dp, _dp_tho=np.einsum("nij,nj->ni", J, q) * 1e3, _q_mm=q_mm)
        kq.update(nguon="0x97 1 kHz", fs=FS_TLM, so_mau=int(len(e)), so_mau_chay=int(m.sum()), dut_quang=doan["dut"],
                  mat_mau=doan["thieu"], che_do=modes, van_toc_rung_mrad_s=(_rms(v[m]) * 1e3).tolist(), _v=v, ten_che_do=" / ".join(TEN_CHE_DO.get(x, str(x)) for x in modes),
                  ma_fw=sorted({int(r["ma_thiet_ke"]) for r in T}), so_hieu_lqg=lqg_moi,
                  rung_enc_mrad=(rms * 1e3).tolist(), rung_enc_tong_mrad=float(np.linalg.norm(rms[:5]) * 1e3),
                  e_max_buoc=np.max(np.abs(e), axis=0).astype(int).tolist(), ngat=bool(any(r["da_ngat"] for r in T)),
                  **_tu_tat(T),
                  rung_khau_uoc_luong_mrad=(np.sqrt(np.mean(rung ** 2, axis=0)) * 1e3).tolist(),
                  co_bu=bool(any(r["apply"] for r in T)),
                  khop_hong=[j + 1 for j in range(6) if np.abs(q[m, j]).max() / dq[j] > LECH_HONG_BUOC[j]
                             or np.abs(e[m, j]).max() >= 32767],          # bão hòa: rung hiện 0 là giả
                  _t=ticks / FS_TLM, _f=f, _chay=chay, _q=q, _e=e, _dq=dq, _nhay_moc=bool(moc),
                  _t_bu=np.asarray([r["tick"] for r in T], float) / FS_TLM, _bu=np.asarray([r["hold"] for r in T], float),
                  _t_ngat=next((r["tick"] / FS_TLM for r in T if r["da_ngat"]), None))
    elif len(L["status"]) > 64:
        S = L["status"]
        t = np.asarray([r["t"] for r in S], float)
        e = np.asarray([r["encoder"] for r in S], float) - np.asarray([r["commanded"] for r in S], float)
        fs = 1.0 / max(1e-3, float(np.median(np.diff(t))))
        chay = np.asarray([bool(r["flags"] & 0x08) for r in S])
        q = (e - e[0]) * dq[None, :]
        f = _bandpass(q, fs)
        m = chay if chay.sum() > 32 else np.ones(len(chay), bool)
        rms = _rms(f[m])
        v = np.gradient(f, 1.0 / fs, axis=0)
        modes = sorted({int(r["mode"]) for r in L["che_do"] if r.get("kq") == "ack"})
        kq.update(nguon=f"STATUS {fs:.0f} Hz (firmware chưa có 0x97)", fs=fs, so_mau=int(len(e)), so_mau_chay=int(m.sum()),
                  dut_quang=0, mat_mau=0, van_toc_rung_mrad_s=(_rms(v[m]) * 1e3).tolist(), _v=v, che_do=modes, ten_che_do=" / ".join(TEN_CHE_DO.get(x, str(x)) for x in modes) or "?",
                  ma_fw=[], rung_enc_mrad=(rms * 1e3).tolist(), rung_enc_tong_mrad=float(np.linalg.norm(rms[:5]) * 1e3),
                  e_max_buoc=np.max(np.abs(e - e[0]), axis=0).astype(int).tolist(), ngat=False, rung_khau_uoc_luong_mrad=[0.0] * 6,
                  co_bu=None, khop_hong=[], _t=t, _f=f, _chay=chay, _q=q, _t_bu=None, _bu=None)
    else:
        raise ValueError(f"{Path(path).name}: không có khung 0x97 và quá ít STATUS — đã bật ghi trước khi chạy quỹ đạo chưa?")
    ma_t = kq.get("ma_tool")
    kq["khop_ma"] = (len(kq["ma_fw"]) == 1 and ma_t is not None and kq["ma_fw"][0] == ma_t) if kq["ma_fw"] else None
    return kq


def _khoang_tin_cay(a: np.ndarray, b: np.ndarray, fs: float, khoi_s: float = 0.5, lan: int = 4000) -> Optional[Tuple[float, float]]:
    """Khoảng tin cậy 95 % của % giảm RMS của b so với a (hai chuỗi cùng quỹ đạo): bốc lại cả khối 0,5 s, cùng khối ở hai lần chạy.
    Chỉ nói về độ ổn định TRONG lần chạy; khác nhau giữa các lần chạy phải đo bằng cách chạy lặp."""
    n = int(khoi_s * fs); k = min(len(a), len(b)) // n
    if k < 6:
        return None
    A, B = ((x[:k * n].reshape(k, n, -1) ** 2).sum(axis=(1, 2)) for x in (a, b))
    i = np.random.default_rng(0).integers(0, k, (lan, k))
    lo, hi = np.percentile(100.0 * (1.0 - np.sqrt(B[i].sum(1) / np.maximum(A[i].sum(1), 1e-300))), [2.5, 97.5])
    return float(lo), float(hi)


def so_sanh_log(paths: Sequence[Path], dq_step=None) -> List[Dict[str, Any]]:
    """Bảng so sánh nhiều lần chạy (cùng quỹ đạo, khác chế độ): % giảm rung so với lần chạy KHÔNG (chế độ 0).
    C59: `giam_%` tính theo rung đầu bút (µm) khi mọi file đều có STATUS; không thì theo góc J1–J5 như cũ. `giam_goc_%` luôn là cách cũ."""
    rows = [phan_tich_log(Path(p), dq_step) for p in paths]
    db = all(r.get("rung_dau_but_um") is not None for r in rows)
    khoa = "rung_dau_but_um" if db else "rung_enc_tong_mrad"
    goc = [r for r in rows if r["che_do"] == [0]]
    b = goc[0] if goc else None
    for r in rows:
        if b is None or b is r or r["khop_hong"] or b["khop_hong"]:      # C43: encoder hỏng thì không có % nào đúng
            r["giam_%"] = r["giam_goc_%"] = 0.0 if b is r else None
            r["giam_ktc"] = r["giam_goc_ktc"] = None
            r["giam_khop_%"] = [0.0] * 6 if b is r else [None] * 6
            continue
        r["giam_%"] = 100.0 * (1.0 - r[khoa] / b[khoa]) if b[khoa] > 0 else None
        r["giam_goc_%"] = 100.0 * (1.0 - r["rung_enc_tong_mrad"] / b["rung_enc_tong_mrad"]) if b["rung_enc_tong_mrad"] > 0 else None
        xa, xb = ((o["_dp"] if db else o["_f"][:, :5])[np.asarray(o["_chay"], bool)] for o in (b, r))
        r["giam_ktc"] = _khoang_tin_cay(xa, xb, r["fs"]) if b[khoa] > 0 and r["fs"] == b["fs"] else None
        ga, gb = (o["_f"][:, :5][np.asarray(o["_chay"], bool)] for o in (b, r))
        r["giam_goc_ktc"] = _khoang_tin_cay(ga, gb, r["fs"]) if b["rung_enc_tong_mrad"] > 0 and r["fs"] == b["fs"] else None
        r["giam_khop_%"] = [100.0 * (1.0 - a / c) if c > 0 else None for a, c in zip(r["rung_enc_mrad"], b["rung_enc_mrad"])]
    return rows


def ve_mot_lan(fig: Any, r: Dict[str, Any], khop: Optional[int] = None) -> None:
    """Vẽ một lần chạy vào `fig`: sai lệch bám, rung 5–40 Hz, phổ, góc bù. Mọi trục góc là độ. khop = 0..5 hoặc None (mọi khớp có động)."""
    from scipy.signal import welch
    fig.clear()
    t, f, q = np.asarray(r["_t"], float), np.degrees(r["_f"]), np.degrees(r["_q"])
    dq_do = np.degrees(r["_dq"]) if r.get("_dq") is not None else np.ones(6)
    chay = np.asarray(r["_chay"], bool)
    i = np.flatnonzero(chay)
    a, b = (max(0, i[0] - int(0.3 * r["fs"])), min(len(t), i[-1] + int(0.8 * r["fs"]))) if len(i) else (0, len(t))
    tt = t - (t[i[0]] if len(i) else t[0])
    ks = [khop] if khop is not None else [j for j in range(6) if np.ptp(q[a:b, j]) > 0] or list(range(6))
    bo_j6 = khop is None and len(ks) > 1 and 5 in ks          # C74: 1 xung J6 = 0,09° nên J6 che hết năm khớp kia; muốn xem thì chọn riêng J6
    ks = [j for j in ks if j != 5] if bo_j6 else ks
    mau = ("#1d4ed8", "#dc2626", "#16a34a", "#d97706", "#7c3aed", "#475569")
    ax = fig.subplots(2, 2)
    hi = min(100.0, 0.45 * r["fs"])
    for j in ks:
        kw = dict(color=mau[j], lw=0.9, label=f"J{j + 1}")
        ax[0, 0].plot(tt[a:b], q[a:b, j], **kw)
        ax[0, 1].plot(tt[a:b], f[a:b, j], **{**kw, "label": f"J{j + 1}: {r['rung_enc_mrad'][j] * DO_MOI_MRAD:.4f}° RMS"})
        x = q[a:b, j][chay[a:b]]
        if len(x) >= 64:
            ff, P = welch(x - x.mean(), fs=r["fs"], nperseg=min(1024, len(x)), detrend="linear")
            m = (ff >= 2) & (ff <= hi)
            ax[1, 0].plot(ff[m], np.sqrt(P[m]), **kw)
        if r.get("_bu") is not None and len(r["_bu"]):
            ax[1, 1].step(np.asarray(r["_t_bu"]) - (t[i[0]] if len(i) else t[0]), r["_bu"][:, j] * dq_do[j], where="post", **kw)
    ax[0, 0].set(title="Góc thực tế − góc mong muốn", xlabel="t (s)", ylabel="độ")
    ax[0, 1].set(title=f"Rung {DAI_RUNG_HZ[0]:g}–{DAI_RUNG_HZ[1]:g} Hz đo bằng encoder", xlabel="t (s)", ylabel="độ")
    ax[1, 0].set(title="Phổ rung khi robot đang chạy", xlabel="tần số (Hz)", ylabel="độ/√Hz")
    bu, t0, tn = r.get("co_bu"), (t[i[0]] if len(i) else t[0]), r.get("_t_ngat")
    if tn is not None:                                   # C43: sau khi tự ngắt, STM32 vẫn tính nhưng không phát xung bù nữa
        ax[1, 1].axvline(tn - t0, color="k", ls="--", lw=1.2)
    ax[1, 1].set(title=f"Góc bù STM32 tính; TỰ NGẮT lúc {tn - t0:.2f} s, sau đó KHÔNG phát ra động cơ" if tn is not None and bu else
                 "Góc bù LQR/LQG " + ("đã đưa vào động cơ" if bu else "STM32 tính, KHÔNG đưa vào động cơ" if bu is False else "(không có dữ liệu)"),
                 xlabel="t (s)", ylabel="độ")
    ax[1, 1].set_xlim(ax[0, 0].get_xlim())
    for o in ax.flat:
        o.grid(alpha=0.3)
        if o.get_legend_handles_labels()[0]:
            o.legend(fontsize=8, loc="upper right")
    fig.suptitle("J6 không vẽ chung (1 xung đã là 0.09°): chọn khớp J6 để xem riêng" if bo_j6 else "", fontsize=9, x=0.01, ha="left", color="#475569")
    fig.tight_layout()


def ve_so_sanh(rows: Sequence[Dict[str, Any]], out_png: Path) -> Path:
    from .ve_rung import ve_so_sanh as ve                       # C59: phần vẽ tách sang ve_rung.py
    return ve(rows, out_png)


def bang_chu(rows: Sequence[Dict[str, Any]]) -> str:
    """Bảng markdown, góc bằng độ. Có đủ STATUS thì kèm rung quy ra đầu bút (µm)."""
    db = bool(rows) and all(r.get("rung_dau_but_um") is not None for r in rows)
    L = ["| Lần chạy | Chế độ | Rung góc J1–J5 (độ) | Giảm % | Khoảng tin cậy 95 % | " + ("Quy ra đầu bút (µm) | Đầu bút giảm % | " if db else "")
         + "Góc rung từng khớp J1–J5 (độ) | Vận tốc rung J1–J5 (độ/s) | Mẫu chạy | Mẫu thiếu | Mã hệ số |"]
    L.append("|---" * (L[0].count("|") - 1) + "|")
    pt = lambda g: "—" if g is None else f"{g:.1f}"
    for r in rows:
        k = r.get("giam_goc_ktc")
        km = {True: "KHỚP", False: "KHÔNG KHỚP", None: "—"}[r["khop_ma"]]
        L.append(f"| {Path(r['file']).name} | {r['ten_che_do']} | {r['rung_enc_tong_mrad'] * DO_MOI_MRAD:.5f} | {pt(r.get('giam_goc_%'))} | "
                 + f"{'—' if k is None else f'{k[0]:.0f} đến {k[1]:.0f}'} | " + (f"{r['rung_dau_but_um']:.1f} | {pt(r.get('giam_%'))} | " if db else "")
                 + " / ".join(f"{x * DO_MOI_MRAD:.5f}" for x in r["rung_enc_mrad"][:5]) + " | " + " / ".join(f"{x * DO_MOI_MRAD:.3f}" for x in r["van_toc_rung_mrad_s"][:5])
                 + f" | {r['so_mau_chay']} | {r['mat_mau']} | {km} |")
    return "\n".join(L)
