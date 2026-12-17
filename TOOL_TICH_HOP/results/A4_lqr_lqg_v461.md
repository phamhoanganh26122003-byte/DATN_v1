# LENH 14 / 14b — Mô hình vật lý, thiết kế LQR/LQG và mô phỏng nhúng `v461` (4000 PPR)

- **Cập nhật LENH 16 (`[CLAUDE 11:03]`)**: 2026-12-17 — Sửa `HOA_QUA` trong [`danh_gia_lqr_lqg_v461.py`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/scripts/danh_gia_lqr_lqg_v461.py) từ `"HOA QUA"` thành **`"HOA QUẢ"`** để khớp đúng quỹ đạo và thời lượng `84,60 / 118,72 s` với [`A4_dong_bo_v461.csv`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/A4_dong_bo_v461.csv) (lệch `0,000 s` trên mọi bài).
- **Trạng thái**: Ứng viên đã kiểm toán tuyến tính `216/216` kèm biên độ ổn định (`>= 14,55 dB`, trễ `>= 30 ms`) và mô phỏng nhúng 1 kHz `90/90` trên **đúng 2 lịch PVT Q46 của LENH 13**; hệ số đã có mặt trong [`firmware_v461_lqg/`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/firmware_v461_lqg/README_LENH15.md) (chỉ quan sát, chưa nạp).
- **Lệnh tái tạo**:
  - Mô hình & bảng so sánh: `python -c "from tich_hop.lqg.mo_hinh import so_sanh_mo_hinh_v461_va_m2026; so_sanh_mo_hinh_v461_va_m2026()"` → [`A4_so_sanh_mo_hinh_v461.json`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/A4_so_sanh_mo_hinh_v461.json)
  - Tổng hợp gain, kiểm 216 ca & biên độ ổn định: `python -m tich_hop.lqg.thiet_ke_v461` → [`lqr_gains_v461.h`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/lqr_gains_v461.h), [`lqg_gains_v461.h`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/lqg_gains_v461.h), [`A4_audit72_v461.json`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/A4_audit72_v461.json)
  - Đánh giá vòng kín 30 kịch bản (90 dòng, chạy subprocess từng bài, `MPLBACKEND=Agg`): `python TOOL_TICH_HOP/scripts/danh_gia_lqr_lqg_v461.py` → [`A4_lqr_lqg_v461.csv`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/A4_lqr_lqg_v461.csv)
  - Kiểm thử đơn vị & tích hợp: `pytest -v E:/GitHub/DATN_v1/TOOL_TICH_HOP/tests/test_a4_lqr_lqg_v461.py`

---

## 1. Sửa dứt điểm 4 yêu cầu của LENH 14b

1. **Khớp đúng 2 lịch của luồng "Dự Án" (LENH 13, commit `708280c`)**:
   - Đợt LENH 14 sơ bộ tự gọi `nguon_v461.trajectory.excel_cycle` nên bị lệch lịch (`em` 38,80 s ngắn hơn `nhanh` 69,44 s). Đợt **LENH 14b** chuyển [`danh_gia_lqr_lqg_v461.py`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/scripts/danh_gia_lqr_lqg_v461.py) sang gọi trực tiếp `tich_hop.dieu_khien.kiem_tra_quy_dao(qd, che_do_lap_lich=..., bu_truoc=False)` với `pvt_nhanh_nhat` (`viet_nhanh_nhat`, PVT Q46) và `em_pvt` (`em_hon`, TOPP + S-curve + PVT Q46).
   - Kết quả thời gian khớp đúng [`A4_dong_bo_v461.csv`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/A4_dong_bo_v461.csv): ví dụ `HOA` có `t_tong = 39,82 s` (`pvt_nhanh_nhat`, `d2 = 37,72 s`) và `55,72 s` (`em_pvt`, `d2 = 53,60 s`); trên cả 5/5 bài đều đảm bảo `em_pvt > pvt_nhanh_nhat`.
2. **Triệt tiêu hoàn toàn ca làm xấu đỉnh `TCP_max` (`cai_thien_max_pct >= 0` ở 90/90 dòng)**:
   - *Hiện trạng đợt 14 cũ*: có **6/90** ca làm xấu `TCP_max`: `A/nhanh/d=0/LQR (-0,62%)`, `A/em/d=0/LQR (-2,39%)`, `HOA_QUA/em/d=0/LQR (-3,38%)`, `HOA_QUA/em/d=0/LQG (-5,57%)`, `B1/em/d=0/LQR (-0,60%)`, `B12/em/d=0/LQG (-3,05%)`.
   - *Nguyên nhân*: tích phân LQR (`alpha_u=0,85`) quá nhạy tại góc cua làm overshoot pha và xung thô trục J6 (`N=1`, `1,571 mrad/bước`) ở LQG đẩy đỉnh sai số tăng nhẹ khi `d=0`.
   - *Cách sửa & kết quả*: tinh chỉnh LQR sang tích phân rò chậm (`alpha_u=0,995`, `r_du=80000`, `LQR_DEADZONE_STEPS=4,0`, `HYST=1,05`) và làm dịu LQG (`r_ctrl=[3500..10000]`, cực `d_m` `-0,2` cho J1–J5, `-3,0` và `K[5,4]=0` cho J6, `LQG_DEADZONE_STEPS=2,0`, `HYST=1,05`). Kết quả mới: **0/90 ca âm `TCP_max`** (`LQR` `[+0,00% .. +4,93%]`, `LQG` `[+4,57% .. +81,07%]`).
3. **Giảm tăng PSD `e_v` của LQG khi nhiễu 0 mrad (`+7,1%..+8,7%` → `<= +0,76%`)**:
   - Xác định tới ~89% lượng tăng PSD ở bản cũ xuất phát từ việc LQG phát `8–10 xung/s` trên trục J6 (`N=1`, mỗi bước tạo bước nhảy vận tốc `1,571 rad/s`). Khi hạ băng thông ước lượng J6 (`K[5,4]=0`, `w_dm[5]=1e-7`, `vq_floor[5]=1,5 mrad`, `deadzone=2,0`, `hyst=1,05`), mức tăng PSD `e_v` của LQG khi `d=0` trên tất cả 10 kịch bản giảm xuống còn **`+0,59% .. +0,76%`** (`cai_thien_psd_pct >= -0,76%`), trong khi vẫn giữ triệt tiêu nhiễu `1..2 mrad` ở mức `+68,12% .. +88,22%`.
4. **Giải thích `max ρ ~ 0,997` và báo biên độ ổn định (`A4_audit72_v461.json`)**:
   - Trị riêng lớn nhất vòng hở của mô hình `v461` tại $T_s = 1\text{ ms}$ đã bằng `0,996380 .. 0,996995` do mode cộng hưởng hộp số hài ít cản ($16,60\text{ Hz}$, $\zeta = 0,035$: $|\exp((-\zeta\omega_n + j\omega_d)T_s)| \approx 0,9964$). Vì vậy `max ρ ~ 0,997` phản ánh chính dao động tự do cơ khí vòng hở chứ không phải bộ điều khiển sát biên bất ổn.
   - Kiểm chứng trực tiếp biên độ khuếch đại (ở trễ xấu nhất `delay = 3 ms`) và trễ cảm biến cho phép trên cả 6 tư thế × 3 khối lượng × 3 độ cứng (`k_scale ∈ {0,7; 1,0; 1,3}`):
     - **LQR `v461`**: biên khuếch đại xấu nhất **`7,849×` (`17,90 dB`)**, chịu trễ cảm biến tối thiểu **`>= 30 ms`**.
     - **LQG `v461`**: biên khuếch đại xấu nhất **`5,342×` (`14,55 dB`)**, chịu trễ cảm biến tối thiểu **`>= 30 ms`**.

---

## 2. Mô hình vật lý `v461` so với `M2026` ([`A4_so_sanh_mo_hinh_v461.json`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/A4_so_sanh_mo_hinh_v461.json))

- **Động học**: $a = (55, 330, 0, 0, 0, 0)\text{ mm}$, $d = (134, 0, 0, 373, 0, 258)\text{ mm}$, $N = (18, 70, 100, 33, 21, 1)$, `4000 PPR`, encoder `4000 counts/vòng`, $T_s = 1\text{ ms}$. FK tại `Q_HOME = [0, 90, 0, 0, -90, 0]°` cho `[428,0; 0,0; 206,0] mm` (sai lệch `5,68e-14 mm`).
- **Khối lượng, cản, ma sát**: `CAD_LINK_MASSES_KG = [7,5041; 1,0470; 4,7463; 2,3141; 1,0767; 0,0409] kg` (tổng khâu động `16,7291 kg`), `bl_v461 = [1,85; 4,2; 3,1; 0,68; 0,32; 0,015] Nms/rad`, `friction_v461 = [0,48; 1,85; 1,42; 0,36; 0,24; 0,012] Nm`.

| Tư thế | `f_load` `M2026` (Hz) [J1..J6] | `f_load` `v461` (Hz) [J1..J6] | $\zeta_{\text{nội}}$ J3 (`M2026` / `v461`) |
|---|---|---|---|
| `HOME` | `[23.81, 14.67, 22.15, 66.00, 73.27, 100.65]` | `[27.87, 14.74, 16.85, 64.94, 81.77, 318.31]` | `0.0842 / 0.0355` |
| `VIET_1` | `[20.91, 17.53, 21.74, 66.59, 73.27, 100.65]` | `[21.05, 16.85, 16.60, 67.66, 81.77, 318.31]` | `0.0827 / 0.0350` |
| `VIET_2` | `[19.54, 16.76, 21.74, 66.59, 73.27, 100.65]` | `[19.72, 16.27, 16.56, 67.66, 81.77, 318.31]` | `0.0826 / 0.0349` |
| `VIET_3` | `[17.79, 15.75, 22.01, 66.07, 73.27, 100.65]` | `[17.95, 15.60, 16.82, 65.86, 81.77, 318.31]` | `0.0837 / 0.0355` |

---

## 3. Kiểm toán 216 ca, biên độ ổn định & đối chiếu Python/C

| Bộ điều khiển (SHA256 header trong `results/`) | Vòng hở `max ρ` | `k_scale=0.7` | `k_scale=1.0` | `k_scale=1.3` | Biên khuếch đại xấu nhất (`d=3ms`) | Trễ cho phép |
|---|---|---|---|---|---|---|
| `LQR v461` (`0c0a96369256...`) | `0.996995` | `72/72` (`0.997421`) | `72/72` (`0.997140`) | `72/72` (`0.996929`) | **`7.849×` (`17.90 dB`)** | **`>= 30 ms`** |
| `LQG v461` (`e5c4fd296d7d...`) | `0.996995` | `72/72` (`0.997672`) | `72/72` (`0.997063`) | `72/72` (`0.997004`) | **`5.342×` (`14.55 dB`)** | **`>= 30 ms`** |

- Đối chiếu Python `float32` vs C DLL `sim_fast_v461.dll` (`use_c_fast=True`): tại `d = 0` và `d = 2 mrad` sai lệch lớn nhất `max|du| <= 5,82e-10` (`<< 1e-5`).

---

## 4. Kết quả 30 kịch bản (90 dòng) trên lịch LENH 13 (`A4_lqr_lqg_v461.csv`)

- **Tổng kết (`90/90 ĐẠT`, `0/90` chu kỳ giới hạn, `osc_flip <= 0,21 /s`)**:
  - **Nhiễu `0 mrad`**: `LQR` TCP RMS `[+0,00% .. +0,56%]`, TCP max `[+0,00% .. +0,51%]`, PSD `[-0,02% .. +0,00%]`; `LQG` TCP RMS `[+2,04% .. +15,20%]`, TCP max `[+4,57% .. +14,23%]`, PSD `[-0,76% .. -0,59%]` (tăng PSD tối đa `0,76%`).
  - **Nhiễu `1 mrad`**: `LQR` TCP RMS `[+3,09% .. +3,81%]`, TCP max `[+0,52% .. +2,91%]`; `LQG` TCP RMS `[+68,12% .. +81,40%]`, TCP max `[+10,68% .. +71,04%]`.
  - **Nhiễu `2 mrad`**: `LQR` TCP RMS `[+5,12% .. +5,48%]`, TCP max `[+2,48% .. +4,93%]`; `LQG` TCP RMS `[+82,18% .. +88,22%]`, TCP max `[+11,34% .. +81,07%]`.

| Bài | Lịch LENH 13 | d2 / tổng (s) | Nhiễu (mrad) | KHONG RMS (mm) | LQR RMS (% ct) | LQG RMS (% ct) | TCP max K / LQR (% ct) / LQG (% ct) (mm) | xung_bu/s LQR / LQG | PSD K / LQR / LQG | Đạt |
|---|---|---|---:|---:|---:|---:|---|---|---|---|
| A | pvt_nhanh_nhat | 14.67 / 16.61 | 0.0 | 0.33704 | 0.33620 (+0.25%) | 0.32727 (+2.90%) | 1.3145 / 1.3105 (+0.30%) / 1.2511 (+4.83%) | 0.20 / 45.60 | 0.1499 / 0.1499 / 0.1509 | Đạt |
| A | pvt_nhanh_nhat | 14.67 / 16.61 | 1.0 | 1.16824 | 1.13133 (+3.16%) | 0.34097 (+70.81%) | 1.9571 / 1.9142 (+2.19%) / 1.1680 (+40.32%) | 1.64 / 55.90 | 0.1505 / 0.1506 / 0.1516 | Đạt |
| A | pvt_nhanh_nhat | 14.67 / 16.61 | 2.0 | 2.28423 | 2.16723 (+5.12%) | 0.37705 (+83.49%) | 3.0353 / 2.9267 (+3.58%) / 1.0868 (+64.20%) | 1.64 / 66.39 | 0.1489 / 0.1489 / 0.1500 | Đạt |
| A | em_pvt | 20.64 / 22.58 | 0.0 | 0.21460 | 0.21460 (+0.00%) | 0.18713 (+12.80%) | 0.4570 / 0.4570 (+0.00%) / 0.3919 (+14.23%) | 0.00 / 26.55 | 0.1228 / 0.1228 / 0.1236 | Đạt |
| A | em_pvt | 20.64 / 22.58 | 1.0 | 1.14111 | 1.10573 (+3.10%) | 0.21226 (+81.40%) | 1.4742 / 1.4312 (+2.91%) / 0.4269 (+71.04%) | 0.29 / 34.79 | 0.1232 / 0.1232 / 0.1240 | Đạt |
| A | em_pvt | 20.64 / 22.58 | 2.0 | 2.27085 | 2.15327 (+5.18%) | 0.26756 (+88.22%) | 2.6979 / 2.5648 (+4.93%) / 0.5106 (+81.07%) | 0.97 / 41.38 | 0.1235 / 0.1235 / 0.1241 | Đạt |
| HOA | pvt_nhanh_nhat | 37.72 / 39.82 | 0.0 | 0.36376 | 0.36305 (+0.20%) | 0.35633 (+2.04%) | 1.3567 / 1.3500 (+0.49%) / 1.2946 (+4.57%) | 0.19 / 49.50 | 0.1574 / 0.1574 / 0.1586 | Đạt |
| HOA | pvt_nhanh_nhat | 37.72 / 39.82 | 1.0 | 1.19794 | 1.15824 (+3.31%) | 0.37438 (+68.75%) | 2.2739 / 2.2341 (+1.75%) / 1.3164 (+42.11%) | 1.30 / 54.75 | 0.1588 / 0.1593 / 0.1601 | Đạt |
| HOA | pvt_nhanh_nhat | 37.72 / 39.82 | 2.0 | 2.31644 | 2.19079 (+5.42%) | 0.41273 (+82.18%) | 3.4213 / 3.2873 (+3.92%) / 1.3955 (+59.21%) | 0.82 / 58.43 | 0.1589 / 0.1588 / 0.1603 | Đạt |
| HOA | em_pvt | 53.60 / 55.72 | 0.0 | 0.22987 | 0.22952 (+0.15%) | 0.20392 (+11.29%) | 0.5268 / 0.5268 (+0.00%) / 0.4763 (+9.58%) | 0.06 / 26.88 | 0.1299 / 0.1299 / 0.1307 | Đạt |
| HOA | em_pvt | 53.60 / 55.72 | 1.0 | 1.16397 | 1.12800 (+3.09%) | 0.23364 (+79.93%) | 1.5762 / 1.5343 (+2.66%) / 0.5089 (+67.72%) | 0.19 / 32.59 | 0.1303 / 0.1303 / 0.1311 | Đạt |
| HOA | em_pvt | 53.60 / 55.72 | 2.0 | 2.29932 | 2.17943 (+5.21%) | 0.29071 (+87.36%) | 2.8405 / 2.7042 (+4.80%) / 0.5861 (+79.37%) | 0.37 / 35.54 | 0.1300 / 0.1300 / 0.1310 | Đạt |
| HOA_QUA | pvt_nhanh_nhat | 82.58 / 84.60 | 0.0 | 0.33352 | 0.33202 (+0.45%) | 0.30951 (+7.20%) | 1.6319 / 1.6237 (+0.51%) / 1.5229 (+6.68%) | 0.13 / 41.37 | 0.1494 / 0.1494 / 0.1505 | Đạt |
| HOA_QUA | pvt_nhanh_nhat | 82.58 / 84.60 | 1.0 | 1.18237 | 1.13883 (+3.68%) | 0.32357 (+72.63%) | 2.5770 / 2.5298 (+1.83%) / 1.5376 (+40.33%) | 0.68 / 45.96 | 0.1485 / 0.1485 / 0.1496 | Đạt |
| HOA_QUA | pvt_nhanh_nhat | 82.58 / 84.60 | 2.0 | 2.33192 | 2.20413 (+5.48%) | 0.36204 (+84.47%) | 3.6976 / 3.5690 (+3.48%) / 1.6214 (+56.15%) | 0.50 / 47.65 | 0.1485 / 0.1485 / 0.1496 | Đạt |
| HOA_QUA | em_pvt | 116.70 / 118.72 | 0.0 | 0.22974 | 0.22951 (+0.10%) | 0.19927 (+13.26%) | 0.6271 / 0.6271 (+0.00%) / 0.5424 (+13.50%) | 0.02 / 25.15 | 0.1264 / 0.1264 / 0.1271 | Đạt |
| HOA_QUA | em_pvt | 116.70 / 118.72 | 1.0 | 1.15390 | 1.11772 (+3.14%) | 0.21992 (+80.94%) | 1.8002 / 1.7740 (+1.46%) / 1.6079 (+10.68%) | 0.15 / 30.56 | 0.1260 / 0.1260 / 0.1269 | Đạt |
| HOA_QUA | em_pvt | 116.70 / 118.72 | 2.0 | 2.31530 | 2.19061 (+5.39%) | 0.27706 (+88.03%) | 3.5810 / 3.4924 (+2.48%) / 3.1751 (+11.34%) | 0.37 / 33.10 | 0.1265 / 0.1265 / 0.1274 | Đạt |
| B1 | pvt_nhanh_nhat | 174.46 / 177.06 | 0.0 | 0.41740 | 0.41579 (+0.39%) | 0.38791 (+7.07%) | 1.8286 / 1.8251 (+0.19%) / 1.6658 (+8.90%) | 0.18 / 43.76 | 0.1517 / 0.1517 / 0.1528 | Đạt |
| B1 | pvt_nhanh_nhat | 174.46 / 177.06 | 1.0 | 1.24093 | 1.19365 (+3.81%) | 0.39561 (+68.12%) | 2.4561 / 2.4434 (+0.52%) / 1.6731 (+31.88%) | 1.02 / 47.94 | 0.1514 / 0.1517 / 0.1525 | Đạt |
| B1 | pvt_nhanh_nhat | 174.46 / 177.06 | 2.0 | 2.42819 | 2.29533 (+5.47%) | 0.43200 (+82.21%) | 3.8516 / 3.7507 (+2.62%) / 3.3851 (+12.11%) | 0.73 / 50.37 | 0.1521 / 0.1522 / 0.1533 | Đạt |
| B1 | em_pvt | 291.22 / 293.86 | 0.0 | 0.24361 | 0.24225 (+0.56%) | 0.20658 (+15.20%) | 0.6526 / 0.6526 (+0.00%) / 0.5742 (+12.01%) | 0.01 / 20.72 | 0.1195 / 0.1195 / 0.1202 | Đạt |
| B1 | em_pvt | 291.22 / 293.86 | 1.0 | 1.24242 | 1.20167 (+3.28%) | 0.23585 (+81.02%) | 2.1265 / 2.0911 (+1.66%) / 1.8962 (+10.83%) | 0.15 / 26.23 | 0.1195 / 0.1195 / 0.1204 | Đạt |
| B1 | em_pvt | 291.22 / 293.86 | 2.0 | 2.45313 | 2.32375 (+5.27%) | 0.30001 (+87.77%) | 4.0931 / 3.9889 (+2.54%) / 3.6257 (+11.42%) | 0.34 / 28.45 | 0.1197 / 0.1197 / 0.1206 | Đạt |
| B12 | pvt_nhanh_nhat | 82.58 / 84.60 | 0.0 | 0.33352 | 0.33202 (+0.45%) | 0.30951 (+7.20%) | 1.6319 / 1.6237 (+0.51%) / 1.5229 (+6.68%) | 0.13 / 41.37 | 0.1494 / 0.1494 / 0.1505 | Đạt |
| B12 | pvt_nhanh_nhat | 82.58 / 84.60 | 1.0 | 1.18237 | 1.13883 (+3.68%) | 0.32357 (+72.63%) | 2.5770 / 2.5298 (+1.83%) / 1.5376 (+40.33%) | 0.68 / 45.96 | 0.1485 / 0.1485 / 0.1496 | Đạt |
| B12 | pvt_nhanh_nhat | 82.58 / 84.60 | 2.0 | 2.33192 | 2.20413 (+5.48%) | 0.36204 (+84.47%) | 3.6976 / 3.5690 (+3.48%) / 1.6214 (+56.15%) | 0.50 / 47.65 | 0.1485 / 0.1485 / 0.1496 | Đạt |
| B12 | em_pvt | 116.70 / 118.72 | 0.0 | 0.22974 | 0.22951 (+0.10%) | 0.19927 (+13.26%) | 0.6271 / 0.6271 (+0.00%) / 0.5424 (+13.50%) | 0.00 / 25.15 | 0.1264 / 0.1264 / 0.1271 | Đạt |
| B12 | em_pvt | 116.70 / 118.72 | 1.0 | 1.15390 | 1.11772 (+3.14%) | 0.21992 (+80.94%) | 1.8002 / 1.7740 (+1.46%) / 1.6079 (+10.68%) | 0.15 / 30.56 | 0.1260 / 0.1260 / 0.1269 | Đạt |
| B12 | em_pvt | 116.70 / 118.72 | 2.0 | 2.31530 | 2.19061 (+5.39%) | 0.27706 (+88.03%) | 3.5810 / 3.4924 (+2.48%) / 3.1751 (+11.34%) | 0.37 / 33.10 | 0.1265 / 0.1265 / 0.1274 | Đạt |

*Kết luận bàn giao*: Các header ứng viên [`results/lqr_gains_v461.h`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/lqr_gains_v461.h) và [`results/lqg_gains_v461.h`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/lqg_gains_v461.h) giữ tại `results/`, sẵn sàng cho LENH 15 sau khi Claude duyệt.
