# Đề xuất xử lý thời gian quỹ đạo V42.5 ở pha A2 (`LENH_ANTIGRAVITY_06` Mốc 1b + bổ sung `[CLAUDE 12:50]`)

- **Trạng thái**: **ĐÃ XONG THỬ NGHIỆM — CHỜ CLAUDE DUYỆT**
- **Cờ mặc định hiện tại**:
  - `MAC_DINH_PHIEN_BAN_XLA = "V42.4"` trong `TOOL_TICH_HOP/tich_hop/ghep_chu.py` (**không đổi**).
  - `MAC_DINH_DINH_THOI_V425 = "tat"` (`ENV_DINH_THOI_V425 = "TOOL_TICH_HOP_V425_RETIME"`) trong `TOOL_TICH_HOP/tich_hop/dinh_thoi_v425.py` (**mặc định TẮT**).
  - `MAC_DINH_HYBRID_W_REF_STEP_S = 300.0` (`ENV_HYBRID_W_REF_STEP_S = "TOOL_TICH_HOP_V425_HYBRID_W_REF"`).
  - `test_01` trong `TOOL_TICH_HOP/tests/test_a2_dieu_khien_app.py`, các nhãn `"V42.4"`, mã nguồn gốc `xu_ly_anh/GOI_THU_PHAP_V42_4_20261213/`, các thư mục firmware/LQR và các file `A3_*` / `LENH_07` đều **không bị sửa**.

---

## 1. Tóm tắt nguyên nhân gốc khiến V42.5 gốc chậm hơn V42.4

Phân tích cục bộ chữ `A` (`results/a2_time_34_20261215/A_Q4_local_decomposition.json`) cho thấy nguyên nhân KHÔNG nằm ở việc tăng số mẫu nguồn hay thay đổi hình học thô:

- Ở nút `21 -> 22` của chữ `A` (`t = 5.0446 s -> 5.1437 s -> 5.1995 s`, `dt = [0.0991, 0.0559] s`), góc định hướng geodesic nhảy từ `0.9420°` lên `13.1835°`, đồng thời góc khớp `q4` biến thiên `[22.4630°, 22.2949°, 7.7398°]`.
- Bước nhảy độ dốc `q4_slope_jump` thực tế đạt **`-9490.6462 STEP/s`**:
  - Khi giữ nguyên vị trí ở tâm (chỉ xét định hướng): `-46.1801 STEP/s`.
  - Khi giữ nguyên định hướng ở tâm (chỉ xét vị trí): `-9491.4091 STEP/s`.
- Tức khi hình học V42.5 tạo nút chuyển hướng sắc kèm phân bố `dt` nguồn không đều/nén cục bộ quanh góc gập, độ dốc `dq/dt` đảo dấu rất gắt giữa hai đoạn kề nhau. Bộ lập lịch `fit_timing` tuyến tính trên toàn trục thời gian phải kéo giãn `dt` để thỏa giới hạn gia tốc khớp `A`, đẩy chữ `A` (50/50) từ `111,12 s` (V42.4) lên `244,74 s` (V42.5 gốc), và tổng 33 ký tự hợp lệ ở 50/50 từ `4159,96 s` lên `5739,92 s` (34 ký tự = `5807,04 s`).

---

## 2. Kết quả thử nghiệm các ứng viên định thời lại trên 34 ký tự

Tất cả các ứng viên giữ nguyên **100% hình học** (`xyz_mm`, `rpy_deg`, `q_deg`, `but_xuong`, trùng `sha256_hinh_hoc` 34/34 ký tự) và tổng thời gian nguồn trước khi qua `fit_timing`. Đường cơ sở (trên 33 ký tự không gồm `H`, vì `H` V42.4 lỗi `> 100 000` mẫu ở `fit_timing`):

- **V42.4 (33 ký tự hợp lệ)**: tổng `d2` = **`4159,96 s`** ở `50/50`; **`16047,42 s`** ở `50/10` (`H` bị `ERROR`).
- **V42.5 gốc**: tổng `d2` 33 ký tự = **`5739,92 s`** (34 ký tự: **`5807,04 s`**) ở `50/50`; 33 ký tự = **`23128,24 s`** (34 ký tự: **`23461,50 s`**) ở `50/10` (`34/34 OK`).

### 2.1. Bảng tổng hợp các ứng viên (Vòng 1 + Quét lai Vòng 2)

| Ứng viên | Nguồn CSV | 50/50 OK | Tổng 33 (s) | Tỉ lệ vs V42.4 (50/50) | Max tỉ lệ &gt;1.2× (50/50) | 50/10 OK | Tổng 33 (s) | Tỉ lệ vs V42.4 (50/10) | Max tỉ lệ &gt;1.2× (50/10) | Pearson TB (hợp lệ / const) | Đạt mọi tiêu chí `[12:50]` |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|---|
| `mapped_V424_time_by_arc` | v1 | 34/34 | 8398,16 | 2,0188× | 33,6× (`Ơ`) | **31/34** | ERROR (`D,Ê,Ơ`) | — | — | — | **LOẠI** |
| `XYZ_arc` | v1 | 34/34 | 5951,32 | 1,4306× | 22,4× (`Ơ`) | **32/34** | ERROR (`Ê,Ơ`) | — | — | — | **LOẠI** |
| `uniform_knots` | v1 &amp; v2 | 34/34 | 3507,62 | 0,8432× | 2,3121× (`T`), **9 chữ &gt;1.2×** | 34/34 | 15117,44 | 0,9420× | 2,3457× (`M`), **9 chữ &gt;1.2×** | **0,0901** (6 hợp lệ / **28 const**) | **KHÔNG ĐẠT** |
| `hybrid (w_ref=100)` | v2 | 34/34 | 943,36 | 0,2268× | 1,0418× (`T`), **0** &gt;1.2× | 34/34 | 4049,44 | 0,2523× | 0,6663× (`T`), **0** &gt;1.2× | 0,1771 (34 / 0 const) | Đạt |
| `hybrid (w_ref=200)` | v2 | 34/34 | 938,70 | 0,2257× | 1,0418× (`T`), **0** &gt;1.2× | 34/34 | 4091,66 | 0,2550× | 0,6862× (`T`), **0** &gt;1.2× | 0,2109 (34 / 0 const) | Đạt |
| `hybrid (w_ref=250)` | v2 | 34/34 | 949,98 | 0,2284× | 1,0418× (`T`), **0** &gt;1.2× | 34/34 | 4252,14 | 0,2650× | 1,0452× (`T`), **0** &gt;1.2× | 0,2304 (34 / 0 const) | Đạt |
| **`hybrid (w_ref=300)` (ĐỀ XUẤT)** | v2 | **34/34** | **994,30** | **0,2390×** | **1,0425× (`T`), 0 &gt;1.2×** | **34/34** | **4316,38** | **0,2690×** | **1,1474× (`T`), 0 &gt;1.2×** | **0,2487 (34 / 0 const)** | **ĐẠT TỐT NHẤT** |
| `hybrid (w_ref=350)` | v2 | 34/34 | 1005,46 | 0,2417× | 1,0425× (`T`), 0 &gt;1.2× | 34/34 | 4478,26 | 0,2791× | **1,2827× (`T`)**, 1 &gt;1.2× | 0,2620 (34 / 0 const) | Không đạt |
| `hybrid (w_ref=400)` | v2 | 34/34 | 1076,22 | 0,2587× | 1,1872× (`T`), 0 &gt;1.2× | 34/34 | 4650,46 | 0,2898× | **1,4489× (`T`)**, 1 &gt;1.2× | 0,2633 (34 / 0 const) | Không đạt |
| `hybrid (w_ref=800)` | v2 | 34/34 | 1403,52 | 0,3374× | 2,3121× (`T`), 1 &gt;1.2× | 34/34 | 6086,32 | 0,3793× | 2,0772× (`T`), 2 &gt;1.2× | 0,2373 (33 / 1 const) | Không đạt |
| `hybrid (w_ref=1500)` | v2 | 34/34 | 1831,22 | 0,4402× | 2,3121× (`T`), 1 &gt;1.2× | 34/34 | 8847,94 | 0,5514× | 2,0772× (`T`), 4 &gt;1.2× | 0,1888 (32 / 2 const) | Không đạt |
| `hybrid (w_ref=3000)` | v2 | 34/34 | 2749,74 | 0,6610× | 2,3121× (`T`), 6 &gt;1.2× | 34/34 | 11677,28 | 0,7277× | 2,0772× (`T`), 5 &gt;1.2× | 0,1492 (24 / 10 const) | Không đạt |
| `joint_Linf_STEP` *(tham chiếu)* | v2 | 34/34 | 935,74 | 0,2249× | 1,0418× (`T`), 0 &gt;1.2× | 34/34 | 4055,80 | 0,2527× | 0,7379× (`T`), 0 &gt;1.2× | 0,1660 (34 / 0 const) | Đạt (nhưng nhịp thấp hơn) |

*(Ghi chú số tổng cả 34 ký tự ở v1: `mapped_V424_time_by_arc` 50/50 = `8467,52 s`; `XYZ_arc` 50/50 = `6025,20 s`; `uniform_knots` 50/50 = `3572,00 s`, 50/10 = `15456,40 s`; `joint_Linf_STEP` 50/50 = `956,86 s`, 50/10 = `4159,48 s`.)*

### 2.2. Lý giải lựa chọn `hybrid (w_ref = 300.0)`

Công thức trong `TOOL_TICH_HOP/tich_hop/dinh_thoi_v425.py` (`retime_hybrid_uniform_linf`):
$$dt_i = \max\!\left(dt_{\text{uniform},i},\; \frac{\Delta q_{L_\infty,i}}{w_{\text{ref}}}\right), \qquad t_{\text{mới}} \leftarrow t_{\text{mới}} \cdot \frac{T_{\text{nguồn}}}{\sum_i dt_i}$$
- Khi `w_ref` quá lớn (`>= 350`), nhánh `dt_uniform` áp đảo trên phần lớn đoạn thẳng nên chữ `T` bị nhảy bậc `dq4` ở các góc cua đẩy `d2` ở `50/10` vượt `1,2×` V42.4 (`1,2827×` tại `w_ref = 350`, `1,4489×` tại `w_ref = 400`).
- Trong các mức thỏa mãn toàn bộ tiêu chí `[CLAUDE 12:50]` (`w_ref ∈ {100, 200, 250, 300}`), **`w_ref = 300.0`** đạt hệ số tương quan nhịp viết **cao nhất (`0,2487`)** trên 34/34 ký tự (`0` ký tự tốc độ hằng) và **`0,2540`** trên 12/12 bài chuẩn (`0` bài tốc độ hằng).
- **Làm rõ nhận xét về "tốc độ hằng" (`28/34`)**: Trong `hybrid_v2_summary.json` và `A2_thoi_gian_34_ky_tu_V425_dinh_thoi_lai_v2.csv`, chính **`uniform_knots`** mới tạo tốc độ trên giấy gần như hằng số ở **28/34 ký tự** (`toc_do_hang=True`, trung bình `0,0901` chỉ tính trên 6 chữ còn lại, hoặc `0,0159` nếu gán `0` cho chữ hằng). Ngược lại, **`hybrid(300)` cho `0/34` ký tự tốc độ hằng** (`r_mean = 0,2487` trên đủ 34 chữ, biến thiên từ `-0,1254` ở `N` đến `+0,6084` ở `Q`), song `0,2487` vẫn là mức tương quan vừa phải do biên độ điều chỉnh tốc độ tại khớp lớn làm khác phân bố tốc độ nguồn V42.5.

---

## 3. Bảng đối chiếu chi tiết 34 ký tự (`V42.4` vs `V42.5 gốc` vs `uniform_knots` vs `hybrid 300` vs `joint_Linf_STEP`)

Nguồn: `TOOL_TICH_HOP/results/A2_thoi_gian_34_ky_tu_V425_dinh_thoi_lai_v2.csv`. Mọi hàng đều `preflight = OK`, `sha_trung = True` và đạt cổng C6 (`cong_c6_dat = True`).

| Ký tự | 50/50 V42.4 (s) | 50/50 V42.5 gốc (s) | 50/50 `uniform` (s) | 50/50 `hybrid(300)` (s) | Tỉ lệ `h300`/V42.4 (50/50) | 50/10 V42.4 (s) | 50/10 V42.5 gốc (s) | 50/10 `uniform` (s) | 50/10 `hybrid(300)` (s) | Tỉ lệ `h300`/V42.4 (50/10) | `r` `uniform` | `r` `h300` | `r` `joint_Linf` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| A | 111,12 | 244,74 | 106,26 | 33,16 | 0,2984× | 359,72 | 1013,44 | 413,24 | 151,14 | 0,4202× | const | 0,3012 | 0,1597 |
| Ă | 287,62 | 239,84 | 167,62 | 45,64 | 0,1587× | 905,34 | 1142,78 | 1024,02 | 195,04 | 0,2154× | const | 0,2370 | 0,2472 |
| Â | 93,30 | 102,64 | 108,04 | 32,28 | 0,3460× | 389,50 | 406,84 | 399,96 | 125,24 | 0,3215× | const | 0,3472 | 0,2542 |
| B | 49,72 | 49,72 | 56,12 | 21,90 | 0,4405× | 276,62 | 276,62 | 311,32 | 94,18 | 0,3405× | const | 0,4319 | 0,3602 |
| C | 112,52 | 112,52 | 72,62 | 16,24 | 0,1443× | 363,24 | 363,24 | 271,50 | 78,14 | 0,2151× | const | 0,1028 | -0,0758 |
| D | 160,70 | 361,60 | 83,62 | 35,76 | 0,2225× | 698,46 | 1209,82 | 421,84 | 167,42 | 0,2397× | 0,1189 | 0,3728 | 0,2486 |
| Đ | 158,74 | 166,68 | 135,48 | 37,92 | 0,2389× | 557,30 | 643,50 | 1111,88 | 165,26 | 0,2965× | const | -0,1063 | -0,0963 |
| E | 181,12 | 181,12 | 99,84 | 19,20 | 0,1060× | 573,96 | 573,96 | 350,00 | 76,64 | 0,1335× | const | 0,2486 | 0,1404 |
| Ê | 65,58 | 364,06 | 130,40 | 31,52 | 0,4806× | 269,68 | 1494,30 | 432,52 | 141,80 | 0,5258× | 0,3682 | 0,4254 | 0,2019 |
| G | 192,94 | 94,34 | 87,84 | 29,84 | 0,1547× | 719,96 | 392,76 | 331,30 | 132,24 | 0,1837× | const | 0,1170 | 0,1051 |
| H | ERROR | 67,12 | 64,38 | 26,24 | *(0,3909 vs 425)* | ERROR | 333,26 | 338,96 | 123,52 | *(0,3706 vs 425)* | const | 0,1531 | 0,1185 |
| I | 121,82 | 31,00 | 57,24 | 11,30 | 0,0928× | 418,00 | 204,42 | 206,48 | 72,60 | 0,1737× | const | 0,2585 | 0,3141 |
| K | 148,06 | 128,68 | 79,28 | 28,98 | 0,1957× | 627,20 | 786,38 | 419,18 | 123,78 | 0,1974× | const | 0,2412 | 0,0900 |
| L | 21,72 | 21,72 | 22,58 | 11,70 | 0,5387× | 126,58 | 126,58 | 92,00 | 48,88 | 0,3862× | const | 0,2831 | 0,2116 |
| M | 73,84 | 75,62 | 156,22 | 18,06 | 0,2446× | 269,28 | 348,20 | 631,66 | 105,52 | 0,3919× | const | 0,5074 | 0,2689 |
| N | 101,38 | 95,56 | 78,12 | 18,90 | 0,1864× | 373,90 | 328,80 | 336,66 | 83,32 | 0,2228× | const | -0,1254 | -0,1373 |
| O | 144,72 | 134,72 | 34,22 | 23,28 | 0,1609× | 499,20 | 829,20 | 258,26 | 93,74 | 0,1878× | const | 0,2427 | 0,0648 |
| Ô | 390,28 | 416,24 | 140,02 | 31,64 | 0,0811× | 1579,60 | 1217,78 | 523,82 | 147,98 | 0,0937× | const | 0,1566 | 0,1568 |
| Ơ | 59,34 | 315,08 | 101,40 | 36,18 | 0,6097× | 308,38 | 1071,38 | 426,96 | 162,44 | 0,5268× | -0,4015 | -0,0606 | -0,0099 |
| P | 183,72 | 190,16 | 115,48 | 30,40 | 0,1655× | 452,98 | 740,56 | 515,92 | 106,50 | 0,2351× | const | 0,4008 | 0,2840 |
| Q | 98,22 | 54,06 | 56,78 | 18,12 | 0,1845× | 406,70 | 252,70 | 273,26 | 76,16 | 0,1873× | const | 0,6084 | 0,3917 |
| R | 58,86 | 56,32 | 117,68 | 27,40 | 0,4655× | 202,86 | 259,28 | 353,40 | 96,54 | 0,4759× | const | 0,4248 | 0,4291 |
| S | 60,82 | 234,00 | 103,54 | 18,46 | 0,3035× | 293,16 | 1181,66 | 472,58 | 104,40 | 0,3561× | 0,0573 | 0,0232 | -0,0578 |
| T | 29,16 | 250,90 | 67,42 | 30,40 | **1,0425×** | 103,94 | 722,30 | 215,90 | 119,26 | **1,1474×** | const | 0,1215 | 0,2467 |
| U | 54,04 | 195,46 | 83,18 | 32,24 | 0,5966× | 184,88 | 825,80 | 311,06 | 103,56 | 0,5601× | 0,3067 | 0,3226 | -0,0105 |
| Ư | 73,66 | 107,68 | 103,88 | 30,14 | 0,4092× | 338,28 | 465,90 | 412,92 | 137,28 | 0,4058× | const | 0,4685 | 0,4097 |
| V | 114,82 | 114,82 | 122,46 | 43,94 | 0,3827× | 534,58 | 534,58 | 424,02 | 146,30 | 0,2737× | const | 0,3712 | 0,2811 |
| X | 164,38 | 376,70 | 238,02 | 44,70 | 0,2719× | 695,10 | 1431,38 | 790,70 | 193,78 | 0,2788× | 0,0912 | 0,2430 | 0,0895 |
| Y | 96,02 | 96,02 | 82,56 | 28,12 | 0,2929× | 388,36 | 388,36 | 325,94 | 119,60 | 0,3080× | const | 0,0369 | -0,1046 |
| Á | 142,38 | 147,28 | 118,18 | 38,92 | 0,2734× | 583,02 | 692,88 | 643,32 | 186,54 | 0,3200× | const | 0,2377 | 0,2202 |
| À | 161,12 | 149,40 | 144,56 | 43,06 | 0,2673× | 777,16 | 570,50 | 694,42 | 172,50 | 0,2220× | const | 0,2274 | 0,2116 |
| Ả | 140,00 | 141,80 | 149,34 | 38,04 | 0,2717× | 551,68 | 715,40 | 445,16 | 181,26 | 0,3286× | const | 0,2921 | 0,2687 |
| Ã | 158,00 | 139,02 | 139,44 | 45,38 | 0,2872× | 592,50 | 530,34 | 626,66 | 193,86 | 0,3272× | const | 0,2197 | 0,2060 |
| Ạ | 150,24 | 350,42 | 148,18 | 41,48 | 0,2761× | 626,30 | 1386,60 | 649,58 | 213,48 | 0,3409× | const | 0,3226 | 0,1573 |

---

## 4. Kiểm tra 12 bài chuẩn qua toàn bộ cổng C6

Nguồn: `TOOL_TICH_HOP/ket_qua/C6_kiem_12_bai_V425_dinh_thoi_lai.csv` (24 hàng = 12 bài × 2 ứng viên `uniform_knots` và `hybrid(300)`).

- **Tất cả `12/12` bài ở cả 2 ứng viên** đều có:
  - `sha_trung = True` (SHA-256 hình học khớp 100%).
  - `preflight = OK`, `≤ 100 000` mẫu, `dat_moi_cong = True` (`B1_Z_max_mm`, `B3x_max_deg`, `dung_2c`, `cong_c6_dat` bảo toàn từ V42.5 gốc).
- **`uniform_knots`**: tổng `t_viet_gd = 11768,03 s` (giảm `27,39%` so với V42.4 `16207,65 s` và `32,99%` so với V42.5 gốc `17562,37 s`), `dt_gd` nằm trong `{0,02; 0,03} s`, Pearson TB = `0,0438` trên 11/12 bài hợp lệ (`B4` tốc độ hằng).
- **`hybrid (w_ref = 300.0)`**: tổng `t_viet_gd` = **`3555,56 s`** (giảm **`78,06%`** so với V42.4 `16207,65 s` và **`79,75%`** so với V42.5 gốc `17562,37 s`), **12/12 bài đều dùng `dt_gd = 0,02 s`**, Pearson TB = **`0,2540`** (`[0,1000 .. 0,3261]`, `12/12` bài hợp lệ).

| Bài | `t_viet` V42.4 (s) | `t_viet` V42.5 gốc (s) | `uniform` `t_viet` (s) | `uniform` `dt_gd` | `uniform` Pearson | `hybrid(300)` `t_viet` (s) | Giảm vs V42.4 | Giảm vs V42.5 gốc | `hybrid(300)` `dt_gd` | `hybrid(300)` Pearson |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| B1 | 983,00 | 1370,74 | 1095,68 | 0,02 | 0,0339 | 309,18 | -68,55% | -77,44% | 0,02 | 0,2148 |
| B2 | 1092,50 | 1670,70 | 988,96 | 0,02 | 0,0676 | 296,98 | -72,82% | -82,22% | 0,02 | 0,3149 |
| B3 | 1618,00 | 2117,12 | 1164,72 | 0,02 | 0,1426 | 350,88 | -78,31% | -83,43% | 0,02 | 0,2301 |
| B4 | 2360,20 | 1274,90 | 1216,08 | 0,02 | const | 410,44 | -82,61% | -67,81% | 0,02 | 0,1000 |
| B5 | 1735,00 | 1920,16 | 1593,93 | 0,03 | 0,0410 | 462,26 | -73,36% | -75,93% | 0,02 | 0,2773 |
| B6 | 1272,00 | 1675,20 | 1252,50 | 0,02 | 0,0130 | 397,84 | -68,72% | -76,25% | 0,02 | 0,3192 |
| B7 | 1481,00 | 1967,10 | 1424,34 | 0,02 | -0,0238 | 470,06 | -68,26% | -76,10% | 0,02 | 0,2364 |
| B8 | 1161,00 | 1313,56 | 783,28 | 0,02 | 0,0146 | 197,34 | -83,00% | -84,98% | 0,02 | 0,2655 |
| B9 | 1070,00 | 444,74 | 339,36 | 0,02 | 0,0787 | 100,28 | -90,63% | -77,45% | 0,02 | 0,2175 |
| B10 | 1274,75 | 1934,30 | 643,32 | 0,02 | 0,1264 | 183,38 | -85,61% | -90,52% | 0,02 | 0,3261 |
| B11 | 1400,00 | 1027,54 | 825,52 | 0,02 | -0,0865 | 236,56 | -83,10% | -76,98% | 0,02 | 0,2468 |
| B12 | 760,20 | 846,31 | 440,34 | 0,02 | 0,0745 | 140,36 | -81,54% | -83,41% | 0,02 | 0,2988 |

---

## 5. Rủi ro, tác động `test_01` và khuyến nghị

1. **Nhịp viết thực tế khi dùng `fit_timing` tuyến tính**: `hybrid(300)` khôi phục biến thiên tốc độ hơn `uniform_knots` (`0` chữ tốc độ hằng vs `28/34`, `r_mean = 0,2487` trên 34 chữ và `0,2540` trên 12 bài), nhưng do nhánh $\Delta q_{L_\infty}/w_{\text{ref}}$ co giãn khoảng thời gian theo bước khớp, phần đường thẳng (nơi nguồn V42.5 vốn có hồ sơ vận tốc riêng) bị kéo gần về `dt_uniform`, tạo độ lệch nhịp mức trung bình so với V42.5 gốc. Ngoài ra, nhánh công việc song song ở `LENH_07` đang đánh giá bộ lập lịch TOPP-RA không đều cho cả trục thời gian sau IK.
2. **Tác động `test_01`**: Hiện tại `MAC_DINH_PHIEN_BAN_XLA = "V42.4"` và `MAC_DINH_DINH_THOI_V425 = "tat"`, nên toàn bộ **`63/63` bài `pytest` đều ĐẠT** (trong đó `test_01` đo V42.4 = `111,12 s`). Nếu về sau Claude duyệt chuyển mặc định sang `V42.5 + hybrid(300)`, thời gian `d2` của chữ `A` (50/50) sẽ từ `244,74 s` (V42.5 gốc) xuống **`33,16 s`** — tức `test_01` sẽ cần quyết định cập nhật có chủ đích của Claude, tuyệt đối không tự ý sửa.
3. **Khuyến nghị hành động sau duyệt**: Giữ nguyên cờ mặc định `"tat"` cho tới khi Claude duyệt chính thức; khi cần bật `V42.5 + hybrid(300)`, dùng `tao_quy_dao(..., che_do_dinh_thoi_v425="hybrid", hybrid_w_ref_step_per_s=300.0)` hoặc biến môi trường `TOOL_TICH_HOP_V425_RETIME=hybrid` và `TOOL_TICH_HOP_V425_HYBRID_W_REF=300.0`.

---

## 6. Lệnh tái tạo đầy đủ

```bat
set OPENBLAS_NUM_THREADS=1
set OMP_NUM_THREADS=1
set MKL_NUM_THREADS=1
set PYTHONDONTWRITEBYTECODE=1
set MPLBACKEND=Agg
set PYTHONHOME=
set TCL_LIBRARY=C:\Users\ADMIN\AppData\Local\Programs\Python\Python314\tcl\tcl8.6
set TK_LIBRARY=C:\Users\ADMIN\AppData\Local\Programs\Python\Python314\tcl\tk8.6
set PYTHONPATH=E:\GitHub\DATN_v1\TOOL_TICH_HOP\results\host_build\deps

:: 1. Quet 34 ky tu vong 1 (v1)
E:\datn\.venv\Scripts\python.exe E:\GitHub\DATN_v1\TOOL_TICH_HOP\scripts\kiem_dinh_thoi_v425_34_va_12.py --mode 34

:: 2. Quet 34 ky tu vong 2 (hybrid 9 muc w_ref + uniform_knots + joint_Linf_STEP + Pearson)
E:\datn\.venv\Scripts\python.exe E:\GitHub\DATN_v1\TOOL_TICH_HOP\scripts\kiem_dinh_thoi_v425_hybrid_v2.py

:: 3. Kiem 12 bai chuan qua cong C6 (uniform_knots vs hybrid 300)
E:\datn\.venv\Scripts\python.exe E:\GitHub\DATN_v1\TOOL_TICH_HOP\scripts\kiem_dinh_thoi_v425_34_va_12.py --mode 12

:: 4. Chay lai toan bo bo kiem thu (63 passed, 7 subtests passed)
E:\datn\.venv\Scripts\python.exe -m pytest -v E:\GitHub\DATN_v1\TOOL_TICH_HOP\tests
```
