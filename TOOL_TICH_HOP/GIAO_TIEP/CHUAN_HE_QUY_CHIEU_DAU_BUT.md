# Chuẩn hệ quy chiếu đầu bút (Claude, 20/12/2026)

Nguồn code duy nhất: `tich_hop/chuan_he_truc.py`. Test tự động: `tests/test_c20_chuan_he_truc.py`.

## 1. Chuẩn

| Mục | Chuẩn |
|---|---|
| Base {0} | DH chuẩn, A_i = Rz(q_i)·Tz(d_i)·Tx(a_i)·Rx(α_i), θ_i = q_i (không cộng offset). +Z0 hướng lên dọc trục khớp 1. Đơn vị mm. |
| Bảng DH | a = (55, 330, 0, 0, 0, 0); d = (134, 0, 0, 373, 0, 258); α = (90, 0, 90, −90, 90, 0)°. Đây là bộ v461 người dùng chốt ngày 17/12. |
| Đầu bút {B} | Trùng khung 6: gốc tại gốc DH6, mũi bút theo +Z6, T_6_B = I. |
| Tư thế trong file Excel | x, y, z (mm) trong {0}. rx, ry, rz (độ) với R = Rz(rz)·Ry(ry)·Rx(rx), trùng `dh_nghich.rpy_sang_R` của v461. |
| Mặt giấy | z = 0 trong {0}. Bút chạm giấy khi z ≤ 0, ấn sâu tối đa 8 mm. |
| World của mô phỏng Simscape (E:\datn) | Theo SolidWorks, trục Y hướng lên (g = −Y), cùng gốc với {0}. p_world = Rx(+90°)·p_base, tức x_W = x_0, y_W = z_0, z_W = −y_0. |

## 2. Kết quả kiểm mô phỏng trong E:\datn\LQR_LQG_Robot_6DOF_v2 (chỉ đọc, không sửa)

- **Cùng quy ước hệ trục với chuẩn (đạt):**
  - Hàm `compute_robot_kinematics.m` cho kết quả trùng DH chuẩn sau khi đổi world → base. Lệch ≤ 0,001 mm khi dùng bộ chiều dài CAD.
  - Trục bút trong CAD trùng +Z6, lệch 1,6e-5°.
  - Mũi bút trong Simscape (`T_Brush_Tip`, dời [0 113 0] mm trên thân bút) trùng `p_tcp_cad0`.
  - Không có góc lệch không (offset) hay đổi dấu khớp nào.
- **Khác chiều dài (chưa đạt):**
  - CAD M2026 và `E:\datn\thong_so_robot.py` dùng d1 = 131, d4 = 365, d6 = 258,615.
  - Chuẩn v461 dùng d1 = 134, d4 = 373, d6 = 258.
  - Cùng một bộ góc khớp, mũi bút theo CAD lệch so với chuẩn:
    - Tại HOME (0, 90, 0, 0, −90, 0)°: v461 cho (428; 0; 206) mm, CAD cho (420; 0; 202,4) mm.
    - Trên 34 chữ: Δx = −7,5 … −5,5 mm; Δy = −1,7 … +3,0 mm; Δz = −0,5 … +2,0 mm.
  - Hệ quả: nạp quỹ đạo của tool vào mô phỏng datn thì nét chữ trong Simscape bị dời khoảng 6–8 mm về phía đế và có chỗ nhấc khỏi giấy tới 2 mm.
- **Excel xuất từ các tool cũ trong datn** (Tool_Quy_Dao_XYZ_*, IK theo 131/365/258,62): góc khớp không dùng chung được với firmware v461.

## 3. Thứ tự quy chuẩn

1. Hệ trục (đã khóa): mọi phần trong TOOL_TICH_HOP gồm IK/FK v461, Excel thời gian thực, mô phỏng LQG (`tcp_batch_v461`) và MATLAB `fk_v461.m` đều đã kiểm trùng chuẩn. Test chặn mọi thay đổi sai về sau.
2. Chiều dài: cần đo trên robot thật để chọn bộ 134/373/258 hay 131/365/258,6 (xem đề xuất đo ở mục 4). Chưa đo thì giữ chuẩn v461 đã chốt.
3. Sau đó mới tối ưu sai lệch, ví dụ độ ấn bút > 8 mm ở 9 chữ.

## 4. Phép đo phân định (người dùng thực hiện, robot đứng yên)

Đưa robot về HOME (0, 90, 0, 0, −90, 0)°, rồi đo mũi bút:

| Đại lượng | Bộ v461 | Bộ CAD |
|---|---|---|
| Khoảng cách ngang từ trục khớp 1 tới mũi bút | 428 mm | 420 mm |
| Độ cao mũi bút so với mặt đế (gốc {0}) | 206 mm | 202,4 mm |

Hai bộ khác nhau 8 mm và 3,6 mm, nên thước thường cũng phân biệt được.
