# LQR / LQG giảm rung trên MATLAB (24/12/2026)

**Mới dùng lần đầu: đọc [`HUONG_DAN_SU_DUNG.txt`](HUONG_DAN_SU_DUNG.txt) trước.** File này là phần kỹ thuật.

Chỉ dùng **góc và vận tốc góc từ encoder động cơ**, không IMU. Không cần toolbox; MATLAB R2016b trở lên.

Mở MATLAB tại thư mục này, gõ `CHAY_TAT_CA`. Ảnh và hệ số ra ở `ket_qua/`. Các file dưới đây nằm trong `cac_buoc/`; quỹ đạo mẫu và chuỗi u để so nằm trong `du_lieu/`.

| File | Bước |
|---|---|
| `b1_tham_so_robot.m` | Thông số robot, driver, trễ đo trên robot thật, giới hạn u, trọng số |
| `b2_dong_hoc.m`, `b2_dong_luc_hoc.m` | Động học DH, M(q), G(q) |
| `b3_mo_hinh_ghep.m` | Mô hình ghép 6 khớp: động cơ – lò xo – khâu, 36 trạng thái, 1 ms |
| `b4_thiet_ke_lqr.m` | Ma trận K (`giai_dare.m` giải Riccati), K_τ |
| `b5_thiet_ke_kalman.m` | Ma trận L, K₂, canh trễ từng khớp |
| `b6_mo_phong.m` | Mô phỏng KHÔNG / LQR / LQG: encoder lượng tử, trễ driver, giới hạn tốc độ bù |
| `b7_ve_do_thi.m` | Đồ thị rung và u |
| `b8_xuat_he_so.m`, `b9_doi_chieu_firmware.m` | Xuất hệ số, so với header đang nạp vào STM32 |
| `b10_doi_chieu_u.m` | So chuỗi u của MATLAB với u do mã C của STM32 tính (`du_lieu/u_ma_C_chu_A.csv`) |
| `b11_in_bang_K.m` | In K, K₂ của từng khớp, ghi `ket_qua/bang_K.csv` |

## Luật điều khiển
u = −K·x_m − K₂·x_e + K_τ·τ, tính bằng bước xung.
- x_m: trạng thái dự báo từ mô hình và quỹ đạo. LQR chỉ dùng phần này.
- x_e: Kalman trên phần dư góc + vận tốc encoder đã canh trễ. LQG thêm phần này.
- τ: mô-men quán tính, trọng lực, ma sát của quỹ đạo, biết trước. K_τ = hệ số·(N + K·X), với X, N là trạng thái và lệnh bù giữ khâu đứng yên khi τ không đổi.
- u là xung cộng vào lệnh STEP; vòng kín của driver HBS57 giữ nguyên.

## Thông số chính
| | K1 | K2 | K3 | K4 | K5 | K6 |
|---|---|---|---|---|---|---|
| Trễ lệnh → encoder (ms) | 18 | 3 | 3 | 3 | 3 | 19 |
| u tối đa cho phép (bước) | 40 | 120 | 160 | 30 | 30 | không bù |
| Tốc độ đổi u (bước/ms) | 2 | 4 | 5 | 4 | 4 | – |
| rw | 2 | 1 | 0,8 | 1,5 | 1 | – |
| Phần bù trực tiếp τ | 0,4 | 0,9 | 0,8 | 0,6 | 0,8 | 0 |
| u lớn nhất khi viết 34 chữ (bước) | 4 | 68 | 40 | 5 | 5 | 0 |

K là ma trận 6 × 36, dùng chung cho LQR và LQG. Phần chính (hàng j, trạng thái của chính khớp j), đơn vị bước:
| | K1 | K2 | K3 | K4 | K5 |
|---|---|---|---|---|---|
| K, góc động cơ | 0,081 | 0,216 | 0,257 | 0,278 | 0,405 |
| K, góc khâu | 0,106 | 0,080 | 0,114 | −0,126 | −0,194 |
| K, vận tốc động cơ (bước/ms) | 0,115 | 0,477 | 0,471 | 0,434 | 0,576 |
| K, vận tốc khâu (bước/ms) | 7,54 | 8,67 | 7,61 | 0,58 | 0,31 |
| K₂, góc động cơ | 0,013 | 0,054 | 0,064 | 0,069 | 0,101 |
| K₂, vận tốc khâu (bước/ms) | 1,26 | 2,17 | 1,90 | 0,14 | 0,08 |
| K_τ (bước / N·m) | −1,13 | −4,86 | −17,15 | −5,05 | −8,15 |
| u lớn nhất, chữ A, LQG (bước) | 4 | 66 | 36 | 3 | 4 |

q_khâu = 1; q_động cơ = 0,001; w_lực = 0,01; phần ma sát khô trong τ 0,7; hệ số tin encoder 0,25; lọc trôi 1 Hz.

## Kết quả (mô phỏng)
| Quỹ đạo | KHÔNG (mm) | LQR | LQG |
|---|---|---|---|
| A | 0,0329 | giảm 68,0 % | giảm 68,1 % |
| M | 0,0357 | giảm 74,1 % | giảm 74,4 % |
| Dấu hỏi | 0,0353 | giảm 76,0 % | giảm 76,6 % |

Khi robot khác mô hình (dấu hỏi), LQR / LQG: khối lượng +25 %: 69,1 / 71,9 %; độ cứng −20 %: 65,0 / 67,1 %; trễ thêm 4 ms: 76,0 / 75,0 %; trễ K2–K5 thật 19 ms: 76,0 / 69,6 %.

Vòng kín ổn định: ρ(A−BK) = 0,9768, ρ(Kalman) = 0,9855. K, K₂, K_τ, L, A, B, E và giới hạn u trùng với header firmware, sai lệch tương đối lớn nhất 3,8·10⁻⁸ (làm tròn số thực 32 bit). Chuỗi u của chữ A (16 981 mẫu) so với mã C của STM32: LQR giống hệt ở 98,9 % số mẫu, LQG 93,5 %, chỗ khác nhau lệch 1 bước.

Đã chạy bằng GNU Octave 8; **chưa chạy trên MATLAB thật**. Ba quỹ đạo mẫu đi từ HOME, viết rồi về HOME, với lịch êm ngày 23/12, chưa qua lớp lọc 109 ms và 84 ms thêm ngày 24/12. Sau khi thêm lớp lọc, rung khi KHÔNG bù đã nhỏ hơn nhiều nên phần trăm giảm trên lịch mới thấp hơn bảng trên (xem `5_tai_lieu/NGUYEN_LY_HOAT_DONG.md`, mục 6). MATLAB chưa có phần khử gợn khớp 4; trọng lực của robot mô phỏng tính phi tuyến theo tư thế. Mã hệ số `0xDE7C2A6B`. Mô hình rung tuyến tính quanh một tư thế viết, chưa có độ rơ hộp số và lực bút–giấy.

