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

### Mô hình Simulink (LQG 6 khớp)
Mở thẳng file `.slx` trong `simulink/` rồi bấm Run, số liệu tự nạp. Cần MATLAB R2024b trở lên.

| File trong `simulink/` | Việc | Cần |
|---|---|---|
| `LQG_6_khop.slx` | Sáu vòng LQG, mỗi khớp đủ các khối và Scope từng chặng; đầu vào là file Excel chữ A của xử lý ảnh (`1_xu_ly_anh/ket_qua/A/11_quy_dao_robot.xlsx`) | Simulink |
| `robot_6dof_lqg.slx` | Cả robot: cơ cấu 3D từ CAD, động cơ, encoder, LQG 6 khớp; cùng quỹ đạo chữ A | thêm Simscape, Simscape Multibody |
| `DUNG_LQG_6_KHOP.m` | Dựng lại cả hai mô hình, chạy, chụp ảnh ra `ket_qua/simulink_6_khop/`, khoảng 2 phút | như trên |
| `co_cau_robot/` | CAD từng chi tiết (`cad/*.STEP`), khối lượng và mô hình cơ cấu gốc mà hai dòng trên dùng | |
| `nap_excel_lqg.m`, `du_lieu_*.mat` | Đọc file Excel quỹ đạo; số liệu hai mô hình tự nạp khi mở | |
| `CHAY_SIMULINK.m`, `DUNG_MO_HINH.m`, `*_c54.m` | Dựng cơ cấu, động cơ, encoder cho mô hình cả robot; `DUNG_LQG_6_KHOP.m` gọi tới. Chạy riêng thì bộ điều khiển là LQG C54 cũ, đừng lấy số đó làm kết quả hiện nay | như trên |

Hệ số K, L trong hai file `.slx` là bản **C116 (31/12)**, đúng bản của tool và firmware.

---

## 4. Các file

| File | Việc | Chuyển từ |
|---|---|---|
| `CHAY_QUY_DAO.m` | File chạy chính: KHÔNG bù và LQG với quỹ đạo bất kỳ; tự chậm lại ở chỗ vượt giới hạn động cơ | |
| `lqr_nhin_truoc.m`, `z_ma_sat.m` | LQR nhìn trước: giải một lần cho cả bài, bù nằm sẵn trong quỹ đạo | `tich_hop/b_lap_lich/lq_nhin_truoc.py` (`tinh_bu`) |
| `tron_nut.m`, `cau_noi_tool.py` | Đổi ra xung nguyên sao cho ít rung; gọi đúng mã `lam_tron_nut` của tool bằng `2_tool_dieu_khien/.venv`. Không có Python thì tròn có hồi tiếp sai số, giảm rung ít hơn | như trên |
| `stm32_lqg.m` | Luật STM32 mỗi 1 ms, bản C116 đang dùng: LQG phần lệch ở đủ 6 khớp; khớp 2, 4 kèm bù gợn bước; khớp 1, 5 thêm phần khử gợn. Đặt `p.bo_lqg = 0` thì chỉ còn Kalman khớp 2 và khử gợn khớp 1, 4, 5 | `4_stm32/…/lqg_rung_khau_v461.c`, `lqg_phan_lech_v461.h` |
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

Rung đầu bút  lúc bút trên giấy, **mô phỏng, KHÔNG có nhiễu động cơ đo thật**:

| Quỹ đạo | KHÔNG (mm) | LQG (mm) | Tổng sai lệch RMS, KHÔNG → LQG (mm) |
|---|---|---|---|
| `acinsxu` | 0,0822 | 0,0285 (giảm 65,3 %) | 0,348 → 0,087 |
| `M` | 0,0419 | 0,0220 (giảm 47,5 %) | 0,390 → 0,058 |
| `A` | 0,0663 | 0,0363 (giảm 45,2 %) | 0,661 → 0,222 |
| `vi_du_tron_xyz` | 0,0494 | 0,0278 (giảm 43,8 %) | 0,355 → 0,111 |
| `A_xu_ly_anh` | 0,0453 | 0,0270 (giảm 40,5 %) | 0,518 → 0,061 |
| `DAU_HOI` | 0,0193 | 0,0180 (giảm 7,0 %) | 0,305 → 0,062 |

Có nhiễu đo thật thì giảm ít hơn, xem `3_lqg_moi/KET_QUA_MO_PHONG.md`.

Chạy ngày 01/01/2027, bản C116, dùng cách tròn xung của tool (cần Python). `acinsxu` chạy dài thêm 3,2 % để không vượt giới hạn động cơ. Khi đầu hoặc cuối bài không ở tư thế nghỉ, phần bù LQR được cho vào/ra dần trong 0,5 s (bản gốc của tool luôn đi từ HOME nên không cần). Các số trên chạy bằng GNU Octave 8; MATLAB R2024b ra cùng số, lệch không quá 0,0001 mm.

Mức giảm rung thấp hơn bản C105 (52–78 %), vì robot mô phỏng ở đây chỉnh theo log ngày 24/12 còn C116 chỉnh theo log robot ngày 28–31/12. Tổng sai lệch thì tương đương. Muốn biết robot thật thì xem báo cáo tiến độ tuần 10.

### Đối chiếu với mã gốc
- **LQR nhìn trước** (chữ A, lịch c62): phần bù LQR lệch tối đa 0,012 xung RMS khi tool dùng đủ 16 robot, 0,6 xung khi tool rút gọn còn 6 tổ hợp.
- **Luật STM32:** đưa cùng đầu vào vào `stm32_lqg.m` và vào mã C rồi so xung bù từng ms, cả sáu quỹ đạo mẫu (191 840 ms). Khớp 3, 4, 6 giống hệt; khớp 1, 2, 5 khác 102, 1 và 10 lần, mỗi lần 1 xung (mã C tính số thực 32 bit, MATLAB 64 bit).

---

## 6. Lưu ý

- `A_xu_ly_anh`, `M`, `DAU_HOI` là quỹ đạo hiện nay, lấy từ `1_xu_ly_anh/ket_qua` (cỡ 40 mm, 15 mm/s). `A.csv` là lịch cũ ngày 23/12, giữ lại vì đi cặp với `doi_chieu/u_ma_C_chu_A.csv`; muốn xem chữ A hiện nay thì dùng `A_xu_ly_anh`.
- Mọi số ở đây là mô phỏng, không thay được số đo trên robot.
