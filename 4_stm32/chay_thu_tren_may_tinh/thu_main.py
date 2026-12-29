"""Chạy main.c THẬT của STM32 trên máy tính Linux (phần cứng giả), với lịch chữ có sẵn, ở cả bốn chế độ. Cần gcc.

    python3 thu_main.py            15 chữ, dấu trong 3_lqg_moi/lich/c62
    python3 thu_main.py A HOA      vài chữ

Đếm số vòng 1 ms firmware tưởng robot đã nghỉ trong khi đang viết (lỗi giật 25 Hz, phải bằng 0), xem có ngắt nhầm không, bù có về 0 và vị trí cuối có đúng không."""
import struct, subprocess, sys, tempfile
from pathlib import Path
import numpy as np

O = Path(__file__).resolve().parent; F = O.parent / "firmware_stm32_khu_gon"; LICH = O.parents[1] / "3_lqg_moi" / "lich" / "c62"
ten = {0: "KHÔNG", 1: "LQR", 4: "LQG", 3: "LQG cũ"}; hong = 0
if hasattr(sys.stdout, "reconfigure"): sys.stdout.reconfigure(encoding="utf-8")
if not (F / "Core/Src/main.c").is_file(): sys.exit("Không có main.c: file này không kèm trong repo, xem mục 'Không kèm trong repo' ở README gốc. Chạy thu_khu_gon.c để thử phần LQG và khử gợn.")
with tempfile.TemporaryDirectory() as d:
    d = Path(d); exe = d / "thu"
    subprocess.run(["gcc", "-std=gnu11", "-O2", "-w", "-ffp-contract=off", "-DROBOT_RUNTIME_TEST", f'-DMAIN_C="{F}/Core/Src/main.c"', "-DPVT_CO=pvt_dang_phat()", f"-I{O}", f"-I{F}/Core/Inc",
                    f"-I{F}/Drivers/CMSIS/Device/ST/STM32H7xx/Include", str(O / "thu_main.c"), str(F / "Core/Src/lqg_rung_khau_v461.c"), "-o", str(exe), "-lm"], check=True)
    for m in ten:
        T = np.zeros(4, int); u = np.zeros(6, int); ds = sys.argv[1:] or sorted(p.stem for p in LICH.glob("*.npz"))
        for c in ds:
            z = np.load(LICH / f"{c}.npz"); n = len(z["dt_slots"]); (d / "vao").write_bytes(struct.pack("i", n) + b"".join(np.ascontiguousarray(z[k], np.int32).tobytes() for k in ("dt_slots", "dp", "v0_raw", "v1_raw")))
            subprocess.run([str(exe), str(d / "vao"), str(d / "ra"), str(m), str(int(m > 0)), "0", "3.35", "2.3"], check=True); o = np.fromfile(d / "ra", np.int32).reshape(-1, 22); i = np.flatnonzero(o[:, 1]); a, b = i[0], i[-1]
            T += [b - a + 1, int((o[a:b, 1] == 0).sum()), int(o[-1, 3] != 0), int((o[-1, 16:22] != z["dp"].sum(0)).any() or o[-1, 10:16].any())]; u = np.maximum(u, np.abs(o[:, 10:16]).max(0))
        hong += T[1] + T[2] + T[3]; print(f"{ten[m]:7s} {len(ds)} chữ, {T[0]} vòng 1 ms: tưởng đã nghỉ {T[1]}, ngắt nhầm {T[2]}, cuối bài sai {T[3]}; xung bù lớn nhất {u.tolist()}")
sys.exit(int(hong > 0))
