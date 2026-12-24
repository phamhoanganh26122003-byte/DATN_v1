"""Khung truyền UART và gói lệnh PVT Q46 (0x2A, 124 byte dữ liệu)."""
import struct

import numpy as np

from ...e_robot_that.stm32_link import protocol as _khung

ARM, HOME, MOVE, STOP, ENABLE, PVT_Q46 = 2, 3, 4, 5, 11, 0x2A
QUEUE_CAP, DEFAULT_BAUDRATE, SUPPORTED_BAUDS = 64, 460800, (460800, 921600, 2000000)
frame, Decoder = _khung.frame, _khung.Decoder
_GOI = struct.Struct("<HH6h6h6I6h6I6h6i")


def pack_pvt_q46_frames(doan, start_seq=0, as_bytes=False):
    """Mỗi đoạn: số slot, hệ số chạy nhanh, dp, v1, vận tốc và gia tốc đầu (tách 32 + 16 bit), giật."""
    if not isinstance(doan, dict):
        from .trajectory import precompute_q46_segments
        doan = precompute_q46_segments(doan, as_arrays=True)
    cot = [np.asarray(doan[k]) for k in ("dp", "v1_raw", "vel_lo", "vel_hi", "acc_lo", "acc_hi", "jrk_q46")]
    ra = [frame(PVT_Q46, (start_seq + i) & 0xFF, _GOI.pack(int(doan["dt_slots"][i]), int(doan["safe_feed_permille"][i]),
                                                          *(int(v) for c in cot for v in c[i]))) for i in range(int(doan["count"]))]
    return b"".join(ra) if as_bytes else ra


def segments_array_to_move_payloads(doan, as_list=True):
    ra = [struct.pack("<I6i", int(dt), *(int(v) for v in d)) for dt, d in doan]
    return ra if as_list else b"".join(ra)


def compute_lookahead_queue_pacing_batch(dang_cho, _dang_gui, con_lai, queue_cap=QUEUE_CAP):
    """Số đoạn gửi tiếp để hàng đợi đầy tới queue_cap − 2."""
    return max(0, min(int(con_lai), int(queue_cap) - 2 - int(dang_cho)))
