# Nguyên lý hoạt động

Robot viết một chữ qua năm chặng. Mỗi chặng ghi rõ vào gì, ra gì, làm thế nào và nằm ở file nào.

| Chặng | Vào | Ra |
|---|---|---|
| 1. Xử lý ảnh | ảnh giấy, video người viết | các nét theo thứ tự, góc bút, độ ấn |
| 2. Ghép chữ | chuỗi chữ gõ vào, cỡ chữ | điểm (X, Y, Z, Roll, Pitch, Yaw) của cả dòng |
| 3. Lập lịch và kiểm | các điểm trên | góc 6 khớp theo thời gian, mỗi 20 ms một nút |
| 4. STM32 phát xung | nút góc khớp | xung tới 6 driver, mỗi 2,5 µs một nhịp |
| 5. LQR/LQG | xung đang phát, encoder | xung bù, mỗi 1 ms |

## 1. Xử lý ảnh: từ mực trên giấy ra nét bút
Thư mục `1_xu_ly_anh/cac_buoc`, đọc theo số.

1. **Đọc ảnh giấy** đã nắn phẳng, 4 điểm ảnh = 1 mm (`b1`).
2. **Tách mực**: trừ nền sáng không đều, ngưỡng Otsu (`b2`).
3. **Tìm tim nét**: làm mảnh Zhang–Suen; khoảng cách từ tim tới mép mực cho bề rộng (`b3`).
4. **Thứ tự và chiều nét**: ảnh tĩnh không cho biết viết nét nào trước, nên lấy từ video tay người viết. Chữ không đủ rõ trong video thì lấy nét mẫu, khớp vào tim nét bằng thuật toán Viterbi (`b4`).
5. **Góc bút và độ ấn**: góc bút đo từ khối 24 mặt dán mã ArUco gắn trên bút, giải bài toán PnP cho từng khung hình. Bề rộng nét đổi ra độ ấn theo bảng đo của ngòi: ấn sâu thì nét rộng (`b5`).
6. **Chuỗi tọa độ êm**: thu về cỡ viết, làm tròn góc gãy, thêm đoạn nhấc bút, chia điểm cách đều thời gian (`b6`).
7. **Xuất Excel** (`b7`) và **kiểm lại**: tô lại chữ theo đúng chuỗi tọa độ rồi so với mực thật (`b8`).

Tool dùng bộ xử lý nét đầy đủ hơn ở `2_tool_dieu_khien/xu_ly_net_chu`; kết quả của 34 chữ và dấu đã đóng gói sẵn trong `xu_ly_net_chu/data/chu_hoan_thien.npz`.

## 2. Ghép chữ
Thư mục `tich_hop/a_ghep_chu`.

- **Cỡ chữ** `u` là chiều cao chữ a, o. Tỉ lệ các chữ khác theo mẫu chữ viết tay của Quyết định 31/2002/QĐ-BGDĐT: b, h, g, k, l, y cao 2,5u; d, đ, p, q cao 2u; dấu thanh nằm trong ô 0,5u.
- **Độ đậm**: mọi chữ có bề rộng nét trung bình 0,14u, như viết bằng cùng một cây bút.
- **Góc bút** chỉ đổi trong lúc đang kéo nét, tối đa 1° mỗi mm. Bút không xoay tại chỗ vì sẽ làm nhòe mực.

## 3. Từ điểm trên giấy tới góc 6 khớp
Thư mục `tich_hop/b_lap_lich`, `tich_hop/c_kiem_an_toan`, `tich_hop/dung_chung`.

**Động học thuận** (bảng DH chuẩn) cho vị trí và hướng đầu bút từ 6 góc khớp:

$$ {}^{j-1}T_j = R_z(\theta_j)\,T_z(d_j)\,T_x(a_j)\,R_x(\alpha_j), \qquad {}^0T_6 = {}^0T_1\,{}^1T_2\cdots{}^5T_6 $$

**Động học ngược** tách cổ tay: ba trục cuối cắt nhau tại một điểm nên tâm cổ tay $p_w = p - d_6 z_6$ cho $\theta_1,\theta_2,\theta_3$, hướng bút cho $\theta_4,\theta_5,\theta_6$. Có tối đa 8 nghiệm, tool chọn nghiệm gần điểm trước nhất để tay không giật.

| Khớp | 1 | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|---|
| a (mm) | 55 | 330 | 0 | 0 | 0 | 0 |
| d (mm) | 134 | 0 | 0 | 373 | 0 | 258 |
| α (độ) | 90 | 0 | 90 | −90 | 90 | 0 |
| Tỉ số truyền | 18 | 70 | 100 | 33 | 21 | 1 |
| Giới hạn góc (độ) | ±170 | 30…130 | −60…90 | ±180 | ±120 | ±360 |

Một vòng động cơ là 4000 xung, encoder cũng 4000 đếm mỗi vòng, nên 1 xung lệnh bằng 1 đếm encoder.

**Lập lịch êm**: tay máy rung khi gia tốc đổi đột ngột, nên lịch được làm êm theo ba lớp.
1. Trần tốc độ, gia tốc từng khớp; gia tốc tăng giảm từ từ trong 0,14 s thay vì nhảy bậc.
2. Trung bình trượt trên hai cửa sổ 109 ms và 84 ms. Cửa sổ dài $T$ triệt đúng tần số $1/T$, tức 9,2 Hz và 11,9 Hz, là hai tần số riêng thấp nhất của mô hình tay máy:

$$ |H(f)| = \left|\frac{\sin \pi f T_1}{\pi f T_1}\cdot\frac{\sin \pi f T_2}{\pi f T_2}\right| $$

3. Khớp 1 và khớp 6 đáp ứng chậm hơn lệnh 18–19 ms, bốn khớp còn lại 3 ms, nên hai khớp này được phát sớm để cả tay tới cùng lúc.

**Kiểm an toàn** trước khi cho chạy: giới hạn góc, tốc độ, gia tốc từng khớp; độ nghiêng bút tối đa 45°; độ ấn tối đa 8 mm; lệch vị trí và hướng đầu bút dọc cả đường.

## 4. STM32 phát xung
Tool gửi từng đoạn gồm thời gian $T$, số xung $\Delta p$, tốc độ đầu $v_0$, tốc độ cuối $v_1$. Trong mỗi đoạn vị trí là đa thức bậc 3:

$$ p(t) = v_0 t + b t^2 + a t^3,\qquad a = \frac{v_0+v_1}{T^2}-\frac{2\Delta p}{T^3},\qquad b = \frac{3\Delta p}{T^2}-\frac{2v_0+v_1}{T} $$

Vị trí và tốc độ liền nhau giữa các đoạn. Số xung cộng dồn bằng số nguyên nên không trôi. Phần phát xung nằm trong firmware không kèm repo; cách tính hệ số ở `tich_hop/dung_chung/nguon_mo/trajectory.py`.

## 5. LQR và LQG giảm rung
Thiết kế: `4_matlab_lqr_lqg` hoặc `tich_hop/d_lqr_lqg` (Python). Chạy trên mạch: `3_stm32_lqr_lqg`.

### Vì sao cần
Động cơ nối với khâu qua hộp số và trục, coi như một lò xo. Khi tăng giảm tốc, lò xo bị xoắn, đầu bút lệch và rung dù động cơ đi đúng lệnh. Bộ điều khiển cộng thêm vài chục xung vào lệnh để động cơ cố ý lệch một chút, giữ cho **khâu** đứng yên.

### Mô hình
Mọi biến là độ lệch so với quỹ đạo mong muốn; $\theta_m$ là góc động cơ quy về khớp, $\theta_l$ là góc khâu, $u$ là lệnh bù:

$$ \ddot\theta_m = \omega_n^2(u-\theta_m) - 2\zeta\omega_n\dot\theta_m + \frac{k(\theta_l-\theta_m)+c(\dot\theta_l-\dot\theta_m)}{J_m} $$

$$ M\ddot\theta_l = k(\theta_m-\theta_l) + c(\dot\theta_m-\dot\theta_l) - B\dot\theta_l - G\theta_l + \tau $$

$\tau$ là mô-men của chính quỹ đạo (quán tính, trọng lực, ma sát), biết trước nên bù thẳng được. Rời rạc hóa 1 ms, ghép cả 6 khớp thành 36 trạng thái: $x_{k+1} = Ax_k + Bu_k + E\tau_k$.

### LQR
Tìm $K$ làm nhỏ nhất tổng: góc khâu lệch, góc động cơ lệch, độ lớn lệnh bù. $K$ có từ phương trình Riccati:

$$ P = A^TPA - A^TPB(R+B^TPB)^{-1}B^TPA + Q,\qquad K = (R+B^TPB)^{-1}B^TPA $$

$$ u = -Kx_m + K_\tau\tau $$

$x_m$ là trạng thái do mô hình tính ra từ quỹ đạo và số xung bù đã phát. LQR ở đây bù theo mô hình, không chờ encoder báo sai.

### LQG
Robot thật khác mô hình (nặng hơn, mềm hơn, trễ hơn). LQG thêm bộ lọc Kalman: so encoder với giá trị mô hình đoán, từ phần chênh $\nu$ ước lượng độ sai $x_e$ rồi bù thêm:

$$ x_e \leftarrow x_e + L\nu,\qquad u = -Kx_m - K_2x_e + K_\tau\tau $$

- Encoder được so với lệnh của đúng thời điểm trước đó để trừ độ trễ từng khớp.
- Phần lệch chậm hơn 1 Hz bỏ qua, để vòng vị trí trong driver tự lo.
- Encoder dao động mạnh thì STM32 tắt dần phần $K_2$ trong 50 ms, LQG trở về LQR.

### Khử gợn khớp 4
Động cơ bước đi không đều, lệch lặp lại mỗi 80 xung. STM32 học biên độ và pha của phần lặp này theo vị trí động cơ rồi phát xung ngược dấu. Có ở cả LQR và LQG.

### Giới hạn để an toàn
Xung bù bị chặn biên độ và tốc độ đổi ở từng khớp, chỉ đổi khi lệch quá vùng trễ, và về 0 khi hết quỹ đạo để robot dừng đúng chỗ. Khớp 6 không bù vì một xung đã là 1,57 mrad, bù chỉ làm giật thêm.

## 6. Đọc số liệu mô phỏng cho đúng
- **Sai số đầu bút**: đầu bút lệch khỏi đường mong muốn, gồm cả phần lệch chậm do trọng lực, quán tính.
- **Rung đầu bút**: chỉ phần dao động nhanh hơn 5 Hz.
- Với lịch êm mặc định, chữ "HOA" cỡ 40 mm, robot mô phỏng đúng mô hình: sai số đầu bút giảm từ 0,262 mm (KHÔNG bù) còn 0,067 mm (LQR, LQG). Rung trên 5 Hz vốn đã rất nhỏ (0,006 mm) nên bù gần như không đổi, có thể nhích lên một chút.
- LQR và LQG gần trùng nhau khi robot mô phỏng đúng mô hình, vì Kalman không có gì để sửa. Chọn robot nặng hơn hoặc mềm hơn ở Tab 3 để thấy khác biệt.
- Encoder nằm ở động cơ nên không thấy trực tiếp khâu rung. Khi có bù, động cơ cố ý đi lệch nên số đo ở encoder có thể tăng dù khâu êm hơn.

## 7. Tra nhanh: muốn đổi gì thì mở đâu
| Muốn đổi | File |
|---|---|
| Tỉ lệ cỡ chữ, khoảng cách, độ đậm nét, cửa sổ lọc êm | `2_tool_dieu_khien/configs/ti_le_chu_viet.json` |
| Trần tốc độ, gia tốc của lịch êm | `tich_hop/b_lap_lich/dieu_khien.py`: `SMOOTH_VMAX_RPS`, `SMOOTH_AMAX_RPS2` |
| Trọng số LQR/LQG | `tich_hop/d_lqr_lqg/lqg_toi_uu.py`, rồi `python -m tich_hop.d_lqr_lqg.xuat_lqg_rung_khau` để ghi lại hệ số cho STM32 |
| Thử tham số trên MATLAB | `4_matlab_lqr_lqg/cac_buoc/b1_tham_so_robot.m` |
| Kích thước robot, giới hạn khớp | `tich_hop/dung_chung/nguon_mo/thong_so_robot.py` |
