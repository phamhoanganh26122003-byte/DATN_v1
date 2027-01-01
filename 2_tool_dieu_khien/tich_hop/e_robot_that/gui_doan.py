"""Bộ gửi đoạn quỹ đạo xuống STM32, thay cho bộ gửi của giao diện gọn (realtime_gon.py, không sửa file đó).

Vì sao thay (30/12/2026): trong 17 lần chạy ngày 29 và 30/12 có 6 lần chữ bị bỏ dở, lần nào cũng ngay sau khi máy tính đứng 0,38-1,13 s.
- Bộ gửi cũ chỉ giữ 16 đoạn 20 ms (0,32 s) trong STM32, máy tính đứng lâu hơn là robot hết đoạn và dừng giữa nét.
- Chạy lại, nó đọc một loạt báo cáo STATUS cũ, tưởng hàng đợi còn trống nên gửi quá 64 đoạn; STM32 trả NACK 4 QUEUE_FULL và nó bỏ cả bài.
Bộ gửi này giữ tới 62 đoạn (1,24 s) và tự đếm số đoạn đang nằm trong STM32 bằng số LỚN NHẤT CÓ THỂ, nên không gửi quá:
  số trong hàng đợi <= số STM32 đã nhận (ACK) - số chắc chắn đã chạy.
STATUS chỉ báo được tới 31. Dưới 31 thì lấy đúng số đó làm mốc; từ 31 trở lên thì tính từ mốc bằng đồng hồ của STM32 và độ dài từng đoạn.
ACK và STATUS được đọc đúng thứ tự STM32 gửi, nên báo cáo cũ không làm sai phép đếm.

Chống mất kết nối: STM32 tự dừng robot nếu 200 ms không nhận được khung nào. Lúc robot viết có thêm một luồng canh, thấy 80 ms chưa ai gửi thì gửi PING.
Mỗi lần luồng nhận khựng quá 0,1 s đều ghi vào log (loai "khung") kèm độ trễ của luồng canh: luồng canh cũng trễ thì do cả máy bận, không trễ thì do cổng USB."""
from __future__ import annotations

import bisect
import gc
import sys
import threading
import time
from typing import Any, Callable, List, Optional

SUC_CHUA = 64          # QUEUE_CAP trong main.c
MUC = 62               # giữ tối đa bấy nhiêu đoạn trong STM32, kể cả đang gửi; bài 20 ms mỗi đoạn là 1,24 s
MUC_CHAC = 30          # Feed dưới 100 %, hoặc đã đổi Feed / tạm dừng giữa bài: chỉ tin số đếm STATUS (tối đa 31)
DANG_BAY = 6           # khung đã gửi chưa được trả lời; 6 khung = 792 byte
GHI_KHUNG_S = 0.1       # luồng nhận khựng lâu hơn thì ghi lại
SLOT_MS = 0.0025       # một nấc thời gian của đoạn PVT


class GuiDoan:
    def __init__(self, link: Any, mod: Any, bao: Optional[Callable[[str], None]] = None, ghi: Optional[Callable[[float, dict], None]] = None) -> None:
        self.l, self.m = link, mod
        self.bao = bao or (lambda _t: None)
        self.ghi = ghi or (lambda _t, _r: None)
        self._uu: set = set()               # luồng đã được nâng ưu tiên
        self.canh_tre = 0.0
        self.kieu = tuple(int(getattr(mod, k)) for k in ("PVT", "PVT_Q46") if hasattr(mod, k))      # một khung một đoạn; kiểu khác thì để bộ gửi cũ
        self.goc = {k: getattr(link, k) for k in ("start_move_stream", "cancel_stream", "pump_move_stream", "send", "_extract_custom_0x95_and_feed")}
        self.feed = 1.0
        self.tin: List[str] = []            # lời báo chờ in; chỉ in ở luồng giao diện
        self.chac = False
        self._xoa()
        link.start_move_stream, link.cancel_stream, link.pump_move_stream = self.bat_dau, self.huy, self.bom
        link.send, link._extract_custom_0x95_and_feed = self.gui, self.nhan

    def _xoa(self) -> None:
        self.bat = False
        self.tong: List[float] = [0.0]      # tổng thời gian (ms) tới hết từng đoạn
        self.cho: dict = {}                 # seq đang chờ ACK
        self.da_nhan = 0                    # số đoạn STM32 đã nhận
        self.moc_xong = 0                   # số đoạn chắc chắn đã lấy khỏi hàng đợi tại mốc
        self.moc_ms = 0.0                   # thời gian đã chạy từ mốc
        self.tick: Optional[int] = None
        self.dang_chay = False
        self.t_nhan = 0.0
        self.can = 0
        self.dung_lau = 0.0
        self.so_khung = 0                   # số lần luồng nhận khựng quá GHI_KHUNG_S
        self.it_nhat: Optional[int] = None  # lúc ít nhất còn bao nhiêu đoạn trong STM32

    # -- đếm --
    def da_xong(self) -> int:
        a = self.moc_xong - 1               # đoạn đang chạy tại mốc, coi như vừa mới bắt đầu
        if a < 0:
            return self.moc_xong
        return max(self.moc_xong, min(self.da_nhan, bisect.bisect_right(self.tong, self.tong[a] + self.moc_ms - 2.0)))      # 2 ms: hai lần làm tròn đồng hồ

    def trong_stm32(self) -> int:
        """Số đoạn nhiều nhất có thể đang nằm trong STM32 hoặc đang trên dây."""
        return self.da_nhan - self.da_xong() + len(self.cho)

    def _status(self, pl: bytes) -> None:
        up, co, q = int.from_bytes(pl[0:4], "little"), pl[4], pl[54] & 0x1F
        chay = bool(co & 8) and not co & 0xC0
        if chay and self.moc_xong == 0 and self.da_nhan:
            self.moc_xong, self.moc_ms = 1, 0.0       # vừa thấy robot chạy: đoạn đầu đã được lấy khỏi hàng đợi
        elif self.tick is not None and chay and self.dang_chay and not self.chac:
            self.moc_ms += float((up - self.tick) & 0xFFFFFFFF)
        self.tick = up
        if self.dang_chay and not co & 8 and q == 0 and self.da_nhan < len(self.tong) - 1:
            self.can += 1
            self.tin.append(f"Máy tính đứng quá lâu nên STM32 hết đoạn, robot khựng lại giữa nét (đoạn {self.da_nhan}/{len(self.tong) - 1}); tool gửi tiếp. Nét chỗ này có thể bị đậm.")
        self.dang_chay = chay
        if q < 31 and self.da_nhan - q >= self.moc_xong:
            self.moc_xong, self.moc_ms = self.da_nhan - q, 0.0
        if chay and self.moc_xong and self.da_nhan < len(self.tong) - 1:
            n = q if q < 31 else self.da_nhan - self.da_xong()
            self.it_nhat = n if self.it_nhat is None else min(self.it_nhat, n)

    def nhan(self, chunk: bytes, now_s: float) -> list:
        if threading.get_ident() not in self._uu:
            self._uu.add(threading.get_ident()); uu_tien_luong()
        ra = self.goc["_extract_custom_0x95_and_feed"](chunk, now_s)
        with self.l._stream_lock:
            if self.bat:
                dung = now_s - self.t_nhan if self.t_nhan else 0.0
                self.dung_lau = max(self.dung_lau, dung)
                if dung > GHI_KHUNG_S:
                    self.so_khung += 1
                    self.ghi(now_s, {"loai": "khung", "dung_s": round(dung, 3), "canh_tre_s": round(self.canh_tre, 3), "da_nhan": self.da_nhan})
                self.canh_tre = 0.0
                self.t_nhan = now_s
                for kind, seq, pl in ra:
                    if int(kind) == self.m.ACK:
                        if self.cho.pop(int(seq), None) is not None:
                            self.da_nhan += 1
                    elif int(kind) == self.m.STATUS and len(pl) >= 57:
                        self._status(bytes(pl))
        return ra

    # -- gửi --
    def gui(self, kind: int, payload: bytes = b"") -> Any:
        k = int(kind)
        if k == int(getattr(self.m, "FEED_OVERRIDE", 0x28)):
            self.feed, self.chac = int.from_bytes(bytes(payload[:2]), "little") / 1000.0, True
        elif k in (self.m.PAUSE, self.m.RESUME):
            self.chac = True                # STM32 giảm rồi tăng tốc dần, đồng hồ không còn cho biết đã chạy mấy đoạn
        return self.goc["send"](kind, payload)

    def bat_dau(self, segments: Any, *, cmd_kind: int = 0) -> None:
        with self.l._stream_lock:
            self.goc["start_move_stream"](segments, cmd_kind=cmd_kind)
            self._xoa()
            s = self.l._stream_segments
            if not s or int(cmd_kind) not in self.kieu:
                return
            t = 0.0
            for x in s:
                t += float(x[0]) * SLOT_MS
                self.tong.append(t)
            self.bat, self.chac = True, self.feed < 1.0
        uu_tien(True)
        threading.Thread(target=self._canh, args=(self.tong,), daemon=True, name="canh_ket_noi").start()

    def _canh(self, bai: list) -> None:
        """Luồng canh của một bài: tự thôi khi bài xong hoặc bị hủy."""
        uu_tien_luong()
        truoc = time.monotonic()
        while self.tong is bai and self.l.is_open:
            time.sleep(0.02)
            nay = time.monotonic()
            self.canh_tre = max(self.canh_tre, nay - truoc - 0.02)
            truoc = nay
            if nay - float(getattr(self.l, "last_ping_tx_ts", 0.0) or 0.0) > 0.08:
                try:
                    self.l.send(self.m.PING, b"")
                except Exception:           # cổng hỏng: để luồng nhận báo mất kết nối
                    return

    def huy(self) -> None:
        with self.l._stream_lock:
            dang = self.bat
            self.goc["cancel_stream"]()
            self._xoa()
        if dang:
            uu_tien(False)

    def bom(self, mcu_queued: int) -> int:
        l = self.l
        while self.tin and threading.current_thread() is threading.main_thread():
            self.bao(self.tin.pop(0))
        if not self.bat:
            return self.goc["pump_move_stream"](mcu_queued)
        if not l.is_open:
            l.cancel_stream()
            return 0
        n = 0
        with l._stream_lock:
            if l._stream_paused:
                return 0
            s = l._stream_segments
            if not s:
                self.bat = False            # gửi xong hoặc đã bị bỏ
                if self.da_nhan and self.da_nhan == len(self.tong) - 1:
                    s1 = f"{self.dung_lau:.2f}".replace(".", ",")
                    self.tin.append(f"Đường truyền: gửi đủ {self.da_nhan} đoạn; máy tính khựng lâu nhất {s1} giây, STM32 lúc ít nhất còn {self.it_nhat or 0} đoạn"
                                    + (f", robot phải dừng chờ {self.can} lần." if self.can else ", không lần nào hết đoạn."))
                uu_tien(False)
                return 0
            muc = MUC_CHAC if self.chac else MUC
            k = min(len(s) - l._stream_idx, muc - self.trong_stm32(), DANG_BAY - len(self.cho))
            if k <= 0:
                return 0
            goi = self.m._proto.pack_pvt_q46_frames if int(l._stream_cmd_kind) == int(getattr(self.m, "PVT_Q46", -1)) else self.m._proto.pack_pvt_frames_batch
            for fr in goi(s[l._stream_idx:l._stream_idx + k], start_seq=0, as_bytes=False):
                with l.lock:                # ghi sổ xong mới nhả khóa cổng, để ACK không tới trước
                    sq = l.send(int(fr[2]), bytes(fr[6:-2]))
                    if sq is None:
                        break
                    self.cho[int(sq)] = 1
                l._unacked_move_seqs.add(int(sq))
                l._stream_unacked_counts[int(sq)] = 1
                l._stream_idx += 1
                n += 1
        return n


def uu_tien_luong() -> None:
    """Nâng ưu tiên của luồng đang gọi (luồng nhận dữ liệu, luồng canh): việc rất ngắn nhưng phải được chạy ngay."""
    if sys.platform == "win32":
        try:
            import ctypes
            k = ctypes.windll.kernel32
            k.GetCurrentThread.restype = ctypes.c_void_p
            k.SetThreadPriority(ctypes.c_void_p(k.GetCurrentThread()), 2)      # THREAD_PRIORITY_HIGHEST
        except Exception:
            pass


_GC = [False]


def uu_tien(bat: bool) -> None:
    """Lúc robot chạy: ưu tiên tiến trình này hơn các chương trình khác và hoãn dọn bộ nhớ của Python. Chạy xong trả lại như cũ."""
    try:
        if bat and gc.isenabled():
            gc.disable(); _GC[0] = True
        elif not bat and _GC[0]:
            gc.enable(); _GC[0] = False
        if sys.platform == "win32":
            import ctypes
            k = ctypes.windll.kernel32
            k.GetCurrentProcess.restype = ctypes.c_void_p
            k.SetPriorityClass(ctypes.c_void_p(k.GetCurrentProcess()), 0x8000 if bat else 0x20)      # ABOVE_NORMAL / NORMAL, không dùng HIGH để máy không bị treo chuột
    except Exception:
        pass
