# LQG giảm rung trên MATLAB

Nạp một quỹ đạo bất kỳ, mô phỏng robot khi KHÔNG bù và khi có LQG, vẽ đồ thị và xuất bảng số. Chỉ dùng **góc và vận tốc góc từ encoder động cơ**, không IMU.

**Dùng lần đầu: đọc [`HUONG_DAN_SU_DUNG.txt`](HUONG_DAN_SU_DUNG.txt) trước.** File này là phần kỹ thuật.

---

## 1. Tổng quan

```text
File quỹ đạo Excel/CSV
   ▼
Đọc, tính góc khớp        nap_quy_dao.m, dong_hoc_nguoc.m
   ▼
LQR nhìn trước b(t)       lqr_nhin_truoc.m → tròn xung: tron_nut.m
   ▼
Robot mô phỏng + luật STM32 mỗi 1 ms    mo_phong_lqg_moi.m, stm32_lqg.m
   ▼
Đồ thị, bảng số           ve_day_du.m → ket_qua/<tên file>/
```

Lệnh động cơ = quỹ đạo + LQR nhìn trước b(t) + LQG phần lệch u(t) + khử gợn, giống tool và firmware trong repo này. K, L đọc thẳng từ `4_stm32/firmware_stm32_khu_gon/Core/Inc/lqg_phan_lech_he_so.h`, nên đổi K, L bằng tool thì MATLAB đổi theo.

---

## 2. Cài đặt

- MATLAB R2016b trở lên, không cần toolbox.
- Nên chạy `2_tool_dieu_khien/CAI_DAT.cmd` một lần để có Python: MATLAB gọi cách tròn xung của tool, giảm rung nhiều hơn. Không có thì vẫn chạy được.
- Chỉ mô hình Simulink mới cần Simulink, Simscape và Simscape Multibody.

---

## 3. Hướng dẫn sử dụng

### Mô phỏng một quỹ đạo
Mở MATLAB tại thư mục này:

```matlab
CHAY_QUY_DAO                          % mở hộp chọn file Excel/CSV
CHAY_QUY_DAO('quy_dao/acinsxu.xlsx')  % chạy thẳng một file
```

Ảnh và bảng ra ở `ket_qua/<tên file>/`.

### Xem mô hình Simulink
Mở `simulink/DUNG_MO_HINH.m`, bấm Run. Cần Simulink, Simscape, Simscape Multibody và thư mục `matlab_lqg_v2` (CAD và cơ cấu, không kèm trong repo). Chương trình tìm ở `E:\datn\matlab_lqg_v2`, không thấy thì hỏi chỗ để. Lần đầu tự dựng `robot_c54_lqg.slx`. Bộ điều khiển trong mô hình này là LQG C54, không phải LQG đang nạp trên robot; đừng lấy số của nó làm kết quả hiện nay.

---

## 4. Các file

| File | Việc | Chuyển từ |
|---|---|---|
| `CHAY_QUY_DAO.m` | File chạy chính: KHÔNG bù và LQG với quỹ đạo bất kỳ; tự chậm lại ở chỗ vượt giới hạn động cơ | |
| `lqr_nhin_truoc.m`, `z_ma_sat.m` | LQR nhìn trước: giải một lần cho cả bài, bù nằm sẵn trong quỹ đạo | `tich_hop/b_lap_lich/lq_nhin_truoc.py` (`tinh_bu`) |
| `tron_nut.m`, `cau_noi_tool.py` | Đổi ra xung nguyên sao cho ít rung; gọi đúng mã `lam_tron_nut` của tool bằng `2_tool_dieu_khien/.venv`. Không có Python thì tròn có hồi tiếp sai số, giảm rung ít hơn | như trên |
| `stm32_lqg.m` | Luật STM32 mỗi 1 ms, bản C105 đang dùng: LQG phần lệch ở khớp 2, 4; khử gợn khớp 1, 5; khớp 3, 6 không bù theo encoder. Đặt `p.bo_lqg = 0` thì là bản C104: Kalman khớp 2, khử gợn khớp 1, 4, 5 | `4_stm32/…/lqg_rung_khau_v461.c`, `lqg_phan_lech_v461.h` |
| `mo_phong_lqg_moi.m` | Robot mô phỏng, chỉnh theo 12 log thật 24/12: trễ, gợn, ma sát đảo chiều, tròn xung | `3_lqg_moi/code/mo_phong_sat_log.py` |
| `lqg_moi_so_lieu.mat` | Hằng số trích từ các file trên | |
| `b1_tham_so_robot.m` | Thông số robot, driver, trễ, giới hạn xung bù | |
| `b2_dong_hoc.m`, `b2_dong_luc_hoc.m` | Động học DH, M(q), G(q) | |
| `b3_mo_hinh_ghep.m` | Mô hình ghép 6 khớp: động cơ – lò xo – khâu, bước 1 ms | |
| `b4_thiet_ke_lqr.m`, `b5_thiet_ke_kalman.m`, `giai_dare.m` | K, L của LQG C54 (trước 26/12), mô hình Simulink dùng | `tich_hop/d_lqr_lqg/lqg_rung_khau.py` |
| `b6_mo_phong.m`, `b8…b12`, `doc_quy_dao.m`, `doi_chieu/` | Phần kiểm của LQG C54, `CHAY_QUY_DAO` không gọi tới. Phải đặt trọng số như trong `CHAY_SIMULINK.m` (dòng `p.rw = …`) rồi mới chạy được | |
| `nap_quy_dao.m`, `dong_hoc_nguoc.m` | Đọc quỹ đạo, tính góc khớp | |
| `ve_day_du.m` | Rung từng khâu, bù rung từng khớp, đầu vào và đầu ra của khớp và đầu bút; bảng `rung_khau.csv` | |
| `b7_ve_do_thi.m`, `ve_robot_3d.m`, `xem_robot_3d.m`, `robot_3d.mat` | Đồ thị; robot 3D từ CAD bản lắp CTR-00 (29 chi tiết). CAD vẽ d1 = 131, d4 = 365 mm; robot chốt 134 và 373 mm nên hộp số 1, 4 được kéo dài 3 và 8 mm cho khít | |

---

## 5. Kết quả

Rung đầu bút 5–40 Hz RMS lúc bút trên giấy, **mô phỏng, KHÔNG có nhiễu động cơ đo thật**:

| Quỹ đạo | KHÔNG (mm) | LQG (mm) | Tổng sai lệch RMS, KHÔNG → LQG (mm) |
|---|---|---|---|
| `acinsxu` | 0,0822 | 0,0181 (giảm 77,9 %) | 0,348 → 0,077 |
| `A_xu_ly_anh` | 0,0453 | 0,0128 (giảm 71,8 %) | 0,518 → 0,055 |
| `A` | 0,0663 | 0,0194 (giảm 70,8 %) | 0,661 → 0,218 |
| `M` | 0,0419 | 0,0142 (giảm 66,2 %) | 0,390 → 0,051 |
| `vi_du_tron_xyz` | 0,0494 | 0,0169 (giảm 65,8 %) | 0,355 → 0,098 |
| `DAU_HOI` | 0,0193 | 0,0093 (giảm 51,9 %) | 0,305 → 0,052 |

**Có nhiễu đo thật thì giảm ít hơn: 46 % (10 chữ × 6 robot), xem `3_lqg_moi/KET_QUA_MO_PHONG.md`.**

Chạy ngày 29/12/2026, bản C105. Các số này dùng cách tròn xung của tool (cần Python). `acinsxu` chạy dài thêm 3,2 % để không vượt giới hạn động cơ. Khi đầu hoặc cuối bài không ở tư thế nghỉ, phần bù LQR được cho vào/ra dần trong 0,5 s (bản gốc của tool luôn đi từ HOME nên không cần). Các số trên chạy bằng GNU Octave 8, chưa chạy bằng MATLAB; phần Simulink chưa chạy lại vì cần MATLAB.

### Đối chiếu với mã gốc
- **LQR nhìn trước** (chữ A, lịch c62): phần bù LQR lệch tối đa 0,012 xung RMS khi tool dùng đủ 16 robot, 0,6 xung khi tool rút gọn còn 6 tổ hợp.
- **Luật STM32:** đưa cùng đầu vào vào `stm32_lqg.m` và vào mã C rồi so xung bù từng ms, cả sáu quỹ đạo mẫu (191 840 ms). Khớp 2, 3, 6 giống hệt; khớp 1, 4, 5 khác 26, 1 và 6 lần, mỗi lần 1 xung (mã C tính số thực 32 bit, MATLAB 64 bit).
- **Bản C104:** thử một quỹ đạo, giống hệt.

---

## 6. Lưu ý

- `A_xu_ly_anh`, `M`, `DAU_HOI` là quỹ đạo hiện nay, lấy từ `1_xu_ly_anh/ket_qua` (cỡ 40 mm, 15 mm/s). `A.csv` là lịch cũ ngày 23/12, giữ lại vì đi cặp với `doi_chieu/u_ma_C_chu_A.csv`; muốn xem chữ A hiện nay thì dùng `A_xu_ly_anh`.
- Mọi số ở đây là mô phỏng, không thay được số đo trên robot.
