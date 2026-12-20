MO PHONG LQG GHEP 6 KHOP TREN MATLAB (20/12/2026, Claude)
- Mo MATLAB, cd vao thu muc nay, go:  chay_lqg_ghep
- Can Signal Processing Toolbox (butter, filtfilt). Octave: pkg load signal (script tu nap).
- Tuy chon dau file chay_lqg_ghep.m: CHU_XEM_CHI_TIET ('H', 'A', 'A_MU', 'DD', ...), CHAY_34_CHU, CHAY_5_TRUONG_HOP, TAU_KIEU.
- Ten chu khong dau: A_MU=Â, E_MU=Ê, O_MU=Ô, A_TRANG=Ă, DD=Đ, O_RAU=Ơ, U_RAU=Ư.
- So sanh KHONG (khong dieu khien) va LQG_GHEP (moi, chi phan hoi 6 encoder dong co). Mo-men tham chieu
  chi vao bo uoc luong Kalman, khong cong vao lenh dong co -> phan giam rung do LQG.
- Da kiem: ban MATLAB (chay bang Octave 20/12) cho TCP RMS chu H 0,3609672028 / 0,2821793730 mm, trung tung so
  voi Python; giam rung dau but H 60,9 % (Python 60,9 %), rung encoder 44,4 % (Python 44,4 %) khi TAU_KIEU='nha_may'.
- Du lieu: du_lieu_lqg_ghep.mat (sinh lai: python scripts_claude/xuat_du_lieu_matlab_lqg_ghep.py <thu_muc_excel_v461>).
- Day la MO PHONG (mo hinh tuyen tinh v461), chua phai robot that.
