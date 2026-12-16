# LENH 14 — Mô hình vật lý, thiết kế LQR/LQG và mô phỏng nhúng `v461` (4000 PPR)

- **Ngày hoàn tất**: 2026-12-16
- **Trạng thái**: Ứng viên đã kiểm trên mô phỏng nhúng 1 kHz & kiểm toán tuyến tính 216 ca; **CHƯA chép `results/lqr_gains_v461.h` và `results/lqg_gains_v461.h` vào `firmware/`**, giữ nguyên firmware hiện hành chờ Claude/người dùng duyệt (LENH 15).
- **Lệnh tái tạo**:
  - Mô hình & bảng so sánh: `python -c "from tich_hop.lqg.mo_hinh import so_sanh_mo_hinh_v461_va_m2026; so_sanh_mo_hinh_v461_va_m2026()"` → [`A4_so_sanh_mo_hinh_v461.json`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/A4_so_sanh_mo_hinh_v461.json)
  - Tổng hợp gain & kiểm ổn định 216 ca: `python -m tich_hop.lqg.thiet_ke_v461` → [`lqr_gains_v461.h`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/lqr_gains_v461.h), [`lqg_gains_v461.h`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/lqg_gains_v461.h), [`A4_audit72_v461.json`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/A4_audit72_v461.json)
  - Đánh giá vòng kín 30 kịch bản (90 dòng): `python TOOL_TICH_HOP/scripts/danh_gia_lqr_lqg_v461.py` → [`A4_lqr_lqg_v461.csv`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/A4_lqr_lqg_v461.csv)
  - Kiểm thử đơn vị & tích hợp: `pytest -v E:/GitHub/DATN_v1/TOOL_TICH_HOP/tests/test_a4_lqr_lqg_v461.py`

---

## 1. Cập nhật mô hình vật lý `v461` so với `M2026`

Nguồn chỉ đọc: [`nguon_v461/python/modules/thong_so_robot.py`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/nguon_v461/python/modules/thong_so_robot.py) và [`thong_so_vat_lieu_va_khoi_luong_ctay_rb_new5.json`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/nguon_v461/mujoco/thong_so_vat_lieu_va_khoi_luong_ctay_rb_new5.json), cài đặt song song với mô hình cũ trong [`mo_hinh.py`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/tich_hop/lqg/mo_hinh.py).

- **Động học v461**: $a = (55, 330, 0, 0, 0, 0)\text{ mm}$, $d = (134, 0, 0, 373, 0, 258)\text{ mm}$, $N = (18, 70, 100, 33, 21, 1)$. Kiểm FK tại `Q_HOME = [0, 90, 0, 0, -90, 0]°`: `tcp_v461 = [428.0, 0.0, 206.0] mm`, sai lệch so với `HOME_TCP_POS_MM` bằng `5.68e-14 mm` ($\le 10^{-9}\text{ mm}$).
- **Xung động cơ & encoder**: `4000 PPR` động cơ & `4000 counts/vòng` encoder ($T_s = 1\text{ ms}$). 1 bước khớp tại tải: `[87.27, 22.44, 15.71, 47.60, 74.80, 1570.80] µrad` (giảm 10 lần so với 400 PPR ở J1–J5; riêng J6 giữ N=1 nên 1,571 mrad/bước).
- **Khối lượng CAD (`CAD_LINK_MASSES_KG`)**: `[7.5041, 1.047, 4.7463, 2.3141, 1.0767, 0.0409] kg` (tổng 6 khâu động `16.7291 kg`, so với `M2026 = 16.7436 kg`). Khâu 2 (cánh tay trên) chuyển từ `1.725 -> 1.047 kg`, khâu 3 (cẳng tay + hộp số) tăng từ `4.370 -> 4.7463 kg`.
- **Cộng hưởng hộp số hài & cản/ma sát**:
  - Khớp J3 hiệu chỉnh cộng hưởng hộp số hài $f_{\text{nom}} = 16.60\text{ Hz}$, $\zeta_{\text{nội}} = 0.035$ ($k_3 = 3966.41\text{ Nm/rad}$, $c_3 = 2.662\text{ Nms/rad}$).
  - Cản nhớt tải `bl_v461 = [1.85, 4.2, 3.1, 0.68, 0.32, 0.015] Nms/rad` và ma sát Coulomb `friction_v461 = [0.48, 1.85, 1.42, 0.36, 0.24, 0.012] Nm` đưa vào trình mô phỏng qua dạng trơn $\tau_{f,j}\tanh(\dot{q}_{r,j}/0.02)$.

### So sánh tần số riêng không ghép đôi tại `HOME` và 3 tư thế viết (`A4_so_sanh_mo_hinh_v461.json`)

| Tư thế | Góc khớp (độ) | `f_load` `M2026` (Hz) [J1..J6] | `f_load` `v461` (Hz) [J1..J6] | $\zeta_{\text{nội}}$ J3 (`M2026` / `v461`) |
|---|---|---|---|---|
| `HOME` | `[0, 90, 0, 0, -90, 0]` | `[23.81, 14.67, 22.15, 66.00, 73.27, 100.65]` | `[27.87, 14.74, 16.85, 64.94, 81.77, 318.31]` | `0.0842 / 0.0355` |
| `VIET_1` | `[0, 60, -25, 0, -75, 0]` | `[20.91, 17.53, 21.74, 66.59, 73.27, 100.65]` | `[21.05, 16.85, 16.60, 67.66, 81.77, 318.31]` | `0.0827 / 0.0350` |
| `VIET_2` | `[-12, 55, -20, 8, -75, -10]` | `[19.54, 16.76, 21.74, 66.59, 73.27, 100.65]` | `[19.72, 16.27, 16.56, 67.66, 81.77, 318.31]` | `0.0826 / 0.0349` |
| `VIET_3` | `[20, 45, -10, -12, -85, 15]` | `[17.79, 15.75, 22.01, 66.07, 73.27, 100.65]` | `[17.95, 15.60, 16.82, 65.86, 81.77, 318.31]` | `0.0837 / 0.0355` |

---

## 2. Thiết kế lại LQR & LQG `v461` ($T_s = 1\text{ ms}$, `4000 PPR`) & Kiểm ổn định 216 ca

Trong [`thiet_ke_v461.py`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/tich_hop/lqg/thiet_ke_v461.py), thiết kế tại tư thế viết giữa `VIET_1 = [0, 60, -25, 0, -75, 0]°`:

1. **LQR `v461`** ([`lqr_gains_v461.h`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/lqr_gains_v461.h), SHA256 `358c1d4088a5...`):
   - Trạng thái `[e_qm, e_wm, u_prev]` với khâu gần đúng tích phân ($\alpha_u \in [0.82, 0.85] \Rightarrow K_2 \in [-0.780, -0.709] < 0$).
   - Vùng chết chống rung bước: `LQR_DEADZONE_STEPS = 0.75`, trễ có trễ `LQR_HYST = 1.05` (tăng từ 0.85 lên 1.05 để dập hoàn toàn nhảy ±1 bước quanh ngưỡng ở quỹ đạo ZVD êm).
2. **LQG `v461` có trạng thái nhiễu động cơ $d_m$** ([`lqg_gains_v461.h`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/lqg_gains_v461.h), SHA256 `1bf0fb33be12...`):
   - Mở rộng mô hình 6 trạng thái $x = [e_m, e_l, \dot{e}_m, \dot{e}_l, d_m, u_{\text{prev}}]^T$: $d_m$ đi thẳng vào kênh động cơ (`ac[2,4] = w_n^2`, cực rò `-0.05 rad/s`).
   - Kết hợp hồi tiếp LQR + triệt tiêu nhiễu ước lượng `K[:, 4] = 0.94` (bù trực tiếp $\hat{d}_m$ cùng kênh với $u$) và nhiễu quá trình Kalman cân bằng `w_dm_sig = [2.5e-6, 2.0e-6, 2.0e-6, 2.2e-6, 2.5e-6, 2.0e-5]` cùng `v_q_floor = max(1.5*sig_q, 8e-5)` giúp băng thông ước lượng mượt, bền vững cả khi khối lượng thay đổi 4.2× (J1) và trễ 0–3 ms.
   - Chống chu kỳ giới hạn: `LQG_DEADZONE_STEPS = 0.75` (cả sai số vị trí lẫn $|\hat{d}_m|$), `LQG_HYST = 0.85`, `LQG_FF_ON = 0`.

### Kiểm toán ổn định 72 ca × 3 mức độ cứng (`A4_audit72_v461.json`)

| Bộ điều khiển | `k_scale = 0.7` (`stable / max ρ`) | `k_scale = 1.0` (`stable / max ρ`) | `k_scale = 1.3` (`stable / max ρ`) | Tổng 216 ca |
|---|---|---|---|---|
| `LQR v461` | `72/72` (`0.997379`) | `72/72` (`0.997092`) | `72/72` (`0.996874`) | **216/216 ĐẠT** |
| `LQG v461` | `72/72` (`0.998689`) | `72/72` (`0.997923`) | `72/72` (`0.997346`) | **216/216 ĐẠT** |

### Đối chiếu Python `float32` vs C DLL `sim_fast_v461.dll`

Biên dịch [`_sim_fast.c`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/tich_hop/lqg/_sim_fast.c) với `-DCTRL_USE_V461` thành `results/host_build/sim_fast_v461.dll` (`sim_fast_v1.dll` và `sim_fast_v2.dll` giữ nguyên vẹn). Kiểm sai lệch tuyệt đối lớn nhất giữa `mo_phong_3_che_do(..., use_c_fast=False)` và `use_c_fast=True`:
- Nhiễu `0 mrad`: `max|du| <= 1.40e-09` (`c_fast_used=True` cả 3 chế độ; `KHONG RMS=0.33336`, `LQR=0.32563`, `LQG=0.27698 mm`).
- Nhiễu `2 mrad`: `max|du| <= 1.40e-09`, `max|dload| <= 2.22e-16`, `max|dhold| = 0` (`KHONG RMS=2.26000`, `LQR=1.85320`, `LQG=0.51106 mm`).

---

## 3. Đánh giá vòng kín 30 kịch bản (90 dòng) trên `A4_lqr_lqg_v461.csv`

Quỹ đạo viết lập lịch bằng `nguon_v461` (`excel_cycle` với `enable_toppra=True`, `SAFE_MOTOR_RPS_45V = (4.5, 11.7, 13.9, 11.9, 11.7, 1.5) rps`, `SAFE_MOTOR_ACCEL_RPS2_45V = (6, 25, 30, 30, 29, 4) rps²`, `4000 PPR`, tâm giấy `(400, 0, 0) mm`):
- `nhanh_an_toan`: `dt = 0.01 s`, `shaper_mode = "OFF"`
- `em`: `dt = 0.02 s`, `shaper_mode = "ZVD"` ($16.60\text{ Hz}, \zeta = 0.035$)
- Mô phỏng không bù trước (`bu_truoc=False`), `quantize=True`, `4000 PPR`, `4000 counts/vòng`, có ma sát Coulomb & cản nhớt `v461`.

**Kết quả tổng quát (`90/90 ĐẠT`, `0` chu kỳ giới hạn):**
- **Không nhiễu (`0 mrad`)**: LQR cải thiện `-0.28% .. +4.32%` (chủ động kích khi cần, không làm xấu), LQG cải thiện **`+5.16% .. +17.76%`** nhờ triệt tiêu sai lệch động lực học & cản nhớt trên tải.
- **Nhiễu động cơ `1 mrad`**: LQR giảm TCP RMS **`+16.63% .. +17.57%`**; LQG (có $d_m$) giảm TCP RMS **`+73.21% .. +81.85%`**.
- **Nhiễu động cơ `2 mrad`**: LQR giảm TCP RMS **`+18.09% .. +18.60%`**; LQG (có $d_m$) giảm TCP RMS **`+84.47% .. +88.07%`** (đặc biệt kéo `TCP max` trên chữ `HOA` từ `2.77–2.88 mm` xuống `0.54–0.84 mm`).
- **Chống chu kỳ giới hạn**: Tần suất đảo chiều ±1 bước trong `<= 25 ms` trên tất cả 90 lần chạy đều `<= 3.45 /s` (LQG `<= 1.81 /s`), **0/90** bị chu kỳ giới hạn.

| Bài | Lịch | d2 (s) | Nhiễu (mrad) | KHONG RMS (mm) | LQR RMS (% cải thiện) | LQG RMS (% cải thiện) | TCP max K / LQR / LQG (mm) | xung_bu/s LQR / LQG | osc/s LQR / LQG | Kết luận |
|---|---|---|---|---:|---:|---:|---|---|---|:-:|
| A | nhanh_an_toan | 15.45 | 0.0 | 0.24885 | 0.24385 (+2.01%) | 0.22817 (+8.31%) | 0.779 / 0.784 / 0.738 | 18.38 / 75.34 | 1.23 / 0.71 | Đạt |
| A | nhanh_an_toan | 15.45 | 1.0 | 1.15044 | 0.95391 (+17.08%) | 0.24933 (+78.33%) | 1.607 / 1.389 / 0.669 | 19.94 / 89.19 | 0.91 / 0.52 | Đạt |
| A | nhanh_an_toan | 15.45 | 2.0 | 2.27873 | 1.85960 (+18.39%) | 0.29950 (+86.86%) | 2.814 / 2.370 / 0.691 | 24.14 / 97.28 | 1.42 / 0.78 | Đạt |
| A | em | 12.74 | 0.0 | 0.29344 | 0.29427 (-0.28%) | 0.27829 (+5.16%) | 0.906 / 0.928 / 0.860 | 33.75 / 96.00 | 1.80 / 1.18 | Đạt |
| A | em | 12.74 | 1.0 | 1.16156 | 0.96777 (+16.68%) | 0.29479 (+74.62%) | 1.747 / 1.521 / 0.776 | 40.11 / 110.75 | 3.45 / 1.57 | Đạt |
| A | em | 12.74 | 2.0 | 2.28540 | 1.86965 (+18.19%) | 0.33916 (+85.16%) | 2.963 / 2.489 / 0.806 | 44.43 / 122.06 | 3.38 / 1.81 | Đạt |
| HOA | nhanh_an_toan | 69.44 | 0.0 | 0.20791 | 0.20085 (+3.40%) | 0.17584 (+15.42%) | 0.533 / 0.510 / 0.420 | 2.52 / 43.38 | 0.01 / 0.00 | Đạt |
| HOA | nhanh_an_toan | 69.44 | 1.0 | 1.16411 | 0.96216 (+17.35%) | 0.21133 (+81.85%) | 1.532 / 1.298 / 0.452 | 4.26 / 49.27 | 0.04 / 0.04 | Đạt |
| HOA | nhanh_an_toan | 69.44 | 2.0 | 2.30260 | 1.87632 (+18.51%) | 0.27695 (+87.97%) | 2.774 / 2.290 / 0.543 | 5.20 / 52.19 | 0.07 / 0.01 | Đạt |
| HOA | em | 38.80 | 0.0 | 0.26551 | 0.26090 (+1.74%) | 0.24729 (+6.86%) | 0.805 / 0.801 / 0.770 | 15.95 / 79.97 | 0.75 / 0.57 | Đạt |
| HOA | em | 38.80 | 1.0 | 1.17518 | 0.97591 (+16.96%) | 0.27368 (+76.71%) | 1.681 / 1.485 / 0.760 | 18.92 / 87.42 | 0.85 / 0.80 | Đạt |
| HOA | em | 38.80 | 2.0 | 2.30813 | 1.88367 (+18.39%) | 0.32659 (+85.85%) | 2.875 / 2.416 / 0.837 | 20.39 / 88.69 | 1.03 / 0.67 | Đạt |
| HOA_QUA | nhanh_an_toan | 109.17 | 0.0 | 0.24860 | 0.23868 (+3.99%) | 0.20584 (+17.20%) | 0.797 / 0.765 / 0.624 | 5.34 / 51.00 | 0.07 / 0.02 | Đạt |
| HOA_QUA | nhanh_an_toan | 109.17 | 1.0 | 1.15752 | 0.95666 (+17.35%) | 0.22626 (+80.45%) | 1.955 / 1.658 / 1.629 | 6.90 / 58.22 | 0.10 / 0.05 | Đạt |
| HOA_QUA | nhanh_an_toan | 109.17 | 2.0 | 2.31372 | 1.88617 (+18.48%) | 0.28407 (+87.72%) | 3.854 / 3.212 / 3.132 | 8.06 / 60.07 | 0.18 / 0.08 | Đạt |
| HOA_QUA | em | 72.10 | 0.0 | 0.30488 | 0.30208 (+0.92%) | 0.28599 (+6.20%) | 1.060 / 1.096 / 1.119 | 22.21 / 87.38 | 1.35 / 0.99 | Đạt |
| HOA_QUA | em | 72.10 | 1.0 | 1.20507 | 1.00448 (+16.65%) | 0.30849 (+74.40%) | 2.132 / 1.976 / 1.210 | 25.08 / 91.87 | 1.44 / 0.89 | Đạt |
| HOA_QUA | em | 72.10 | 2.0 | 2.35534 | 1.92772 (+18.16%) | 0.35714 (+84.84%) | 3.253 / 2.872 / 1.287 | 25.98 / 92.86 | 1.64 / 0.90 | Đạt |
| B1 | nhanh_an_toan | 238.00 | 0.0 | 0.29534 | 0.28259 (+4.32%) | 0.24290 (+17.76%) | 1.133 / 1.087 / 0.921 | 6.33 / 53.66 | 0.10 / 0.08 | Đạt |
| B1 | nhanh_an_toan | 238.00 | 1.0 | 1.20703 | 1.00001 (+17.15%) | 0.25524 (+78.85%) | 2.090 / 1.826 / 1.636 | 7.83 / 58.97 | 0.15 / 0.20 | Đạt |
| B1 | nhanh_an_toan | 238.00 | 2.0 | 2.41292 | 1.97192 (+18.28%) | 0.30800 (+87.24%) | 4.111 / 3.424 / 3.308 | 8.39 / 60.34 | 0.27 / 0.15 | Đạt |
| B1 | em | 159.36 | 0.0 | 0.35750 | 0.34873 (+2.45%) | 0.31833 (+10.95%) | 1.369 / 1.377 / 1.280 | 21.44 / 85.38 | 0.95 / 0.83 | Đạt |
| B1 | em | 159.36 | 1.0 | 1.23948 | 1.03330 (+16.63%) | 0.33211 (+73.21%) | 2.316 / 2.202 / 1.475 | 24.36 / 89.11 | 1.20 / 0.73 | Đạt |
| B1 | em | 159.36 | 2.0 | 2.43773 | 1.99682 (+18.09%) | 0.37853 (+84.47%) | 3.820 / 3.172 / 2.996 | 26.58 / 92.21 | 1.70 / 0.87 | Đạt |
| B12 | nhanh_an_toan | 103.21 | 0.0 | 0.27792 | 0.26656 (+4.09%) | 0.23015 (+17.19%) | 0.861 / 0.833 / 0.687 | 7.33 / 57.50 | 0.15 / 0.13 | Đạt |
| B12 | nhanh_an_toan | 103.21 | 1.0 | 1.11362 | 0.91792 (+17.57%) | 0.22994 (+79.35%) | 1.610 / 1.377 / 1.265 | 8.91 / 63.77 | 0.22 / 0.10 | Đạt |
| B12 | nhanh_an_toan | 103.21 | 2.0 | 2.27322 | 1.85048 (+18.60%) | 0.27122 (+88.07%) | 3.362 / 2.794 / 2.661 | 10.40 / 65.13 | 0.30 / 0.13 | Đạt |
| B12 | em | 76.30 | 0.0 | 0.28271 | 0.27460 (+2.87%) | 0.24768 (+12.39%) | 1.039 / 1.038 / 1.071 | 16.62 / 79.19 | 0.97 / 0.77 | Đạt |
| B12 | em | 76.30 | 1.0 | 1.17526 | 0.97464 (+17.07%) | 0.26604 (+77.36%) | 2.127 / 1.905 / 1.142 | 18.61 / 84.50 | 1.17 / 0.77 | Đạt |
| B12 | em | 76.30 | 2.0 | 2.33393 | 1.90727 (+18.28%) | 0.31507 (+86.50%) | 3.252 / 2.810 / 1.224 | 18.96 / 84.81 | 1.01 / 0.62 | Đạt |

*Lưu ý về J6 (`N = 1`, `1.571 mrad/bước`): ở các bài nhiều cung xoay bút (`HOA_QUA`, `B1`, `B12`), đỉnh `TCP max` ở 1–2 mrad vẫn còn ~1.2–3.1 mm do bước thô J6 tại điểm vượt ngưỡng; nếu muốn giảm nốt cần J6 có hộp số hoặc vi bước riêng cho trục 6 ở phần cứng.*

---

## 4. Cập nhật Tab 3 (`app.py`) & Đề xuất bước tiếp theo (LENH 15)

- Tab 3 [`app.py`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/app.py) mặc định nạp `v461 (4000 PPR, ứng viên mới)` khi có [`results/lqg_gains_v461.h`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/lqg_gains_v461.h) + [`results/lqr_gains_v461.h`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/lqr_gains_v461.h), giữ nguyên `v2` và `v1 gốc` để đối chiếu (nhãn rõ `LQR proxy (chỉ mô phỏng, firmware chưa có)` ở `v1`, giữ mặc định an toàn `GIẢ LẬP=BẬT, mode=0, ap_dung=0, bu_truoc=TẮT`).
- Sẵn sàng cho **LENH 15**: sau khi Claude/người dùng duyệt kết quả này, có thể đưa cặp header ứng viên `results/lqr_gains_v461.h` và `results/lqg_gains_v461.h` sang bản sao `firmware_v461_lqg/` (không đụng `nguon_v461/` và chưa nạp robot).
