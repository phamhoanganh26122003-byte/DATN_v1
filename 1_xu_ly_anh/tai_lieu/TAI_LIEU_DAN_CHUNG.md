# Tài liệu dẫn chứng của từng bước

Số trong ngoặc vuông từ [1] đến [24] trùng danh mục tài liệu của báo cáo thuyết minh. Đường dẫn file tính từ `1_xu_ly_anh/ma_nguon/`; `thu_vien/` là `giai_doan_1_do_tu_video/thu_vien/`.

| Bước | Phương pháp | File mã | Tài liệu |
|---|---|---|---|
| 2 | Nhận tem ArUco trên khối 24 mặt | `thu_vien/tu_the_but/tim_tem_giai_pnp.py` | [1] |
| 2 | Mô hình máy ảnh, khử méo ống kính | `thu_vien/tu_the_but/`, `thu_vien/to_giay_va_muc/nan_phang_to_giay.py` | [2] |
| 2 | Giải tư thế khối mã: sai số chiếu lại nhỏ nhất (Levenberg–Marquardt) | `thu_vien/tu_the_but/tim_tem_giai_pnp.py` | [3], [4] |
| 2 | Loại tem nhận nhầm (RANSAC), nghiệm đầu (SQPnP) | `thu_vien/tu_the_but/tim_tem_giai_pnp.py` | [5], [6] |
| 2 | Bám điểm giữa hai khung hình (Lucas–Kanade), giảm ảnh hưởng điểm lệch (Huber) | `thu_vien/tu_the_but/tim_tem_giai_pnp.py`, `lam_muot_rts_se3.py` | [26], [25] |
| 2 | Lọc Kalman, làm mượt ngược RTS trên SE(3) | `thu_vien/tu_the_but/loc_kalman_se3.py`, `lam_muot_rts_se3.py` | [7], [8], [9] |
| 3 | Tư thế tờ A4 từ bốn góc (PnP phẳng) | `thu_vien/to_giay_va_muc/nan_phang_to_giay.py` | [10] |
| 4 | Ngưỡng tách mực Otsu | `giai_doan_2_tim_net/b04_tim_net.py` | [11] |
| 4 | Làm mảnh nét Zhang–Suen | `giai_doan_2_tim_net/b04_tim_net.py` | [12] |
| 4 | Bề rộng nét từ khoảng cách tới mép mực | `giai_doan_2_tim_net/b04_tim_net.py` | [13] |
| 6 | Ghép đường bút với tim nét (Viterbi) | `giai_doan_2_tim_net/tim_thu_tu.py` | [14] |
| 6 | Đường tim nét bị kéo méo ở chỗ nét gặp nhau, nên không lấy thẳng đường tim | `giai_doan_2_tim_net/duong_tay.py` | [27] |
| 6 | Lông bút trễ sau tay cầm | `giai_doan_2_tim_net/duong_tay.py` | [21] |
| 6 | Chỉnh đường bút để nét tô khớp hình chữ gốc bằng tối ưu | `giai_doan_2_tim_net/duong_tay.py` | [22]; khác ở chỗ khởi đầu từ đường tay đo trong video, không từ khung xương |
| 6 | Chấm thứ tự nét (DTW) | `giai_doan_2_tim_net/tim_thu_tu.py` | [15] |
| 7, 8 | Làm trơn có phạt đạo hàm; bậc ba vì tay người viết có độ giật nhỏ nhất | `giai_doan_3_don_gian/b07_don_gian_net.py`, `b08_don_gian_goc.py` | [16], [17] |
| 9 | Nét rộng theo độ ấn | `giai_doan_3_don_gian/b09_luc_an.py` | [21], [22] cho quan hệ; trị số là bảng khai của tool |
| 11 | Bảng DH, động học ngược | `../../2_tool_dieu_khien/` | [18], [19] |
| 11 | Lập lịch tốc độ dọc đường đi trong giới hạn từng khớp | `../../2_tool_dieu_khien/tich_hop/b_lap_lich/` | [20] |
| Tâm xoay | Vệt mực bị kéo sau cán bút | `xem_va_kiem/tam_xoay.py` | [21], [22] |
| Tâm xoay | Khoảng tin cậy; chọn và chấm trên hai nửa khác nhau | đã tính khi lập báo cáo | [23], [24] |

## Phần tự chọn, chưa có tài liệu
Các phần dưới đây do nhóm đặt ra cho bài toán này. Căn cứ là phép kiểm trên 34 video, không phải tài liệu.

| Phần | Căn cứ |
|---|---|
| Cách ghép đường tay với vết mực và các hằng số của `duong_tay.py` (bước 6) | Chạy 34 chữ: phủ mực trung bình 92,4 % (trước 90,8 %), tràn 6,7 % (trước 7,4 %), hình so trước và sau |
| Dò vòng gờ trên cán để bù độ trượt của khối mã (bước 2) | Báo cáo mục 2.3 |
| Chỗ bút quay đầu thành vòng nhỏ, hai nhánh cách 1,8 mm (bước 7) | Báo cáo mục 3.8 |
| Tâm xoay nằm trên trục cán, cách đáy khối mã 72 mm, khi bút nghiêng | Báo cáo mục 4.4. Tài liệu [21], [22] chỉ xét cán thẳng đứng |
| Các ngưỡng ĐẠT của bước 12 và của phép kiểm trục bút | Báo cáo bảng 1.1, mục 4.2 |

## Đã kiểm tới đâu
- Tên bài, tác giả, tạp chí, số trang và DOI của mọi tài liệu đã đối chiếu với Crossref ngày 28/12/2026; Crossref không ghi bài nào bị rút. Riêng [22] là bản arXiv, không có trên Crossref.
- [22] đã đọc phần mô hình bút trong file PDF có sẵn trên máy; bài ghi rõ cán bút thẳng đứng. [21] đã đọc phần mô hình và kết quả đo qua bản web của tạp chí, bằng công cụ tóm lược.
- [27] chỉ kiểm thông tin xuất bản, chưa đọc toàn văn.
- Các tài liệu còn lại là bài gốc của thuật toán, mới kiểm thông tin xuất bản, chưa đọc lại toàn văn.

## Danh mục
1. S. Garrido-Jurado, R. Muñoz-Salinas, F.J. Madrid-Cuevas, M.J. Marín-Jiménez, 'Automatic generation and detection of highly reliable fiducial markers under occlusion', Pattern Recognition, 47(6), tr. 2280–2292, 2014. [doi.org/10.1016/j.patcog.2014.01.005](https://doi.org/10.1016/j.patcog.2014.01.005)
2. Z. Zhang, 'A flexible new technique for camera calibration', IEEE Transactions on Pattern Analysis and Machine Intelligence, 22(11), tr. 1330–1334, 2000. [doi.org/10.1109/34.888718](https://doi.org/10.1109/34.888718)
3. K. Levenberg, 'A method for the solution of certain non-linear problems in least squares', Quarterly of Applied Mathematics, 2(2), tr. 164–168, 1944. [doi.org/10.1090/qam/10666](https://doi.org/10.1090/qam/10666)
4. D.W. Marquardt, 'An algorithm for least-squares estimation of nonlinear parameters', Journal of the Society for Industrial and Applied Mathematics, 11(2), tr. 431–441, 1963. [doi.org/10.1137/0111030](https://doi.org/10.1137/0111030)
5. M.A. Fischler, R.C. Bolles, 'Random sample consensus', Communications of the ACM, 24(6), tr. 381–395, 1981. [doi.org/10.1145/358669.358692](https://doi.org/10.1145/358669.358692)
6. G. Terzakis, M. Lourakis, 'A consistently fast and globally optimal solution to the Perspective-n-Point problem', Computer Vision – ECCV 2020, LNCS, Springer, tr. 478–494, 2020. [doi.org/10.1007/978-3-030-58452-8_28](https://doi.org/10.1007/978-3-030-58452-8_28)
7. R.E. Kalman, 'A new approach to linear filtering and prediction problems', Journal of Basic Engineering, 82(1), tr. 35–45, 1960. [doi.org/10.1115/1.3662552](https://doi.org/10.1115/1.3662552)
8. H.E. Rauch, F. Tung, C.T. Striebel, 'Maximum likelihood estimates of linear dynamic systems', AIAA Journal, 3(8), tr. 1445–1450, 1965. [doi.org/10.2514/3.3166](https://doi.org/10.2514/3.3166)
9. T.D. Barfoot, P.T. Furgale, 'Associating uncertainty with three-dimensional poses for use in estimation problems', IEEE Transactions on Robotics, 30(3), tr. 679–693, 2014. [doi.org/10.1109/TRO.2014.2298059](https://doi.org/10.1109/TRO.2014.2298059)
10. T. Collins, A. Bartoli, 'Infinitesimal plane-based pose estimation', International Journal of Computer Vision, 109(3), tr. 252–286, 2014. [doi.org/10.1007/s11263-014-0725-5](https://doi.org/10.1007/s11263-014-0725-5)
11. N. Otsu, 'A threshold selection method from gray-level histograms', IEEE Transactions on Systems, Man, and Cybernetics, 9(1), tr. 62–66, 1979. [doi.org/10.1109/TSMC.1979.4310076](https://doi.org/10.1109/TSMC.1979.4310076)
12. T.Y. Zhang, C.Y. Suen, 'A fast parallel algorithm for thinning digital patterns', Communications of the ACM, 27(3), tr. 236–239, 1984. [doi.org/10.1145/357994.358023](https://doi.org/10.1145/357994.358023)
13. G. Borgefors, 'Distance transformations in digital images', Computer Vision, Graphics, and Image Processing, 34(3), tr. 344–371, 1986. [doi.org/10.1016/S0734-189X(86)80047-0](https://doi.org/10.1016/S0734-189X%2886%2980047-0)
14. G.D. Forney, 'The Viterbi algorithm', Proceedings of the IEEE, 61(3), tr. 268–278, 1973. [doi.org/10.1109/PROC.1973.9030](https://doi.org/10.1109/PROC.1973.9030)
15. H. Sakoe, S. Chiba, 'Dynamic programming algorithm optimization for spoken word recognition', IEEE Transactions on Acoustics, Speech, and Signal Processing, 26(1), tr. 43–49, 1978. [doi.org/10.1109/TASSP.1978.1163055](https://doi.org/10.1109/TASSP.1978.1163055)
16. P.H.C. Eilers, 'A perfect smoother', Analytical Chemistry, 75(14), tr. 3631–3636, 2003. [doi.org/10.1021/ac034173t](https://doi.org/10.1021/ac034173t)
17. T. Flash, N. Hogan, 'The coordination of arm movements: an experimentally confirmed mathematical model', The Journal of Neuroscience, 5(7), tr. 1688–1703, 1985. [doi.org/10.1523/JNEUROSCI.05-07-01688.1985](https://doi.org/10.1523/JNEUROSCI.05-07-01688.1985)
18. J. Denavit, R.S. Hartenberg, 'A kinematic notation for lower-pair mechanisms based on matrices', Journal of Applied Mechanics, 22(2), tr. 215–221, 1955. [doi.org/10.1115/1.4011045](https://doi.org/10.1115/1.4011045)
19. B. Siciliano, L. Sciavicco, L. Villani, G. Oriolo, 'Robotics: Modelling, Planning and Control', Springer, 2009. [doi.org/10.1007/978-1-84628-642-1](https://doi.org/10.1007/978-1-84628-642-1)
20. J.E. Bobrow, S. Dubowsky, J.S. Gibson, 'Time-optimal control of robotic manipulators along specified paths', The International Journal of Robotics Research, 4(3), tr. 3–17, 1985. [doi.org/10.1177/027836498500400301](https://doi.org/10.1177/027836498500400301)
21. A. Karimov, M. Strelnikov, S. Mazin, D. Goryunov, S. Leonov, D. Butusov, 'Physically motivated model of a painting brush for robotic painting and calligraphy', Robotics, 13(6), bài 94, 2024. [doi.org/10.3390/robotics13060094](https://doi.org/10.3390/robotics13060094)
22. S. Wang, J. Chen, X. Deng, S. Hutchinson, F. Dellaert, 'Robot calligraphy using pseudospectral optimal control in conjunction with a novel dynamic brush model', arXiv:1911.08002, 2020. [doi.org/10.48550/arXiv.1911.08002](https://doi.org/10.48550/arXiv.1911.08002)
23. B. Efron, R. Tibshirani, 'Bootstrap methods for standard errors, confidence intervals, and other measures of statistical accuracy', Statistical Science, 1(1), tr. 54–75, 1986. [doi.org/10.1214/ss/1177013815](https://doi.org/10.1214/ss/1177013815)
24. M. Stone, 'Cross-validatory choice and assessment of statistical predictions', Journal of the Royal Statistical Society, Series B, 36(2), tr. 111–133, 1974. [doi.org/10.1111/j.2517-6161.1974.tb00994.x](https://doi.org/10.1111/j.2517-6161.1974.tb00994.x)
25. P.J. Huber, 'Robust estimation of a location parameter', The Annals of Mathematical Statistics, 35(1), tr. 73–101, 1964. [doi.org/10.1214/aoms/1177703732](https://doi.org/10.1214/aoms/1177703732)
26. S. Baker, I. Matthews, 'Lucas-Kanade 20 years on: a unifying framework', International Journal of Computer Vision, 56(3), tr. 221–255, 2004. [doi.org/10.1023/B:VISI.0000011205.11775.fd](https://doi.org/10.1023/B:VISI.0000011205.11775.fd)
27. Z.-W. Su, Z.-S. Cao, Y.-Z. Wang, 'Interpretation of ambiguous zone to improve thinning results of handwritten Chinese characters', International Journal of Pattern Recognition and Artificial Intelligence, 24(2), tr. 303–320, 2010. [doi.org/10.1142/S0218001410007932](https://doi.org/10.1142/S0218001410007932)
