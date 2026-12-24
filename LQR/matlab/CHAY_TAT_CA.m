% CHAY_TAT_CA - LQR / LQG giam rung robot 6 bac, dau vao CHI encoder (goc + van toc), KHONG IMU.
% Mo MATLAB (R2016b tro len, khong can toolbox) tai thu muc nay roi go: CHAY_TAT_CA
clear; clc; tm = fileparts(mfilename('fullpath')); addpath(tm); if ~exist(fullfile(tm,'ket_qua'),'dir'), mkdir(fullfile(tm,'ket_qua')); end
p = b1_tham_so_robot();                                              % 1. tham so
tk.s = b3_mo_hinh_ghep(p, p.q_tk);                                   % 2-3. dong luc hoc, mo hinh ghep
[tk.K, rho_lqr, tk.KT] = b4_thiet_ke_lqr(p, tk.s);                   % 4. K, KT
[tk.L, tk.K2, tk.d_ref, tk.d_m, rho_kf] = b5_thiet_ke_kalman(p, tk.s, tk.K);   % 5. L, K2
fprintf('On dinh: rho(A-BK) = %.6f, rho(Kalman) = %.6f (phai < 1)\n', rho_lqr, rho_kf); assert(rho_lqr < 1 && rho_kf < 1);
b11_in_bang_K(p, tk, fullfile(tm,'ket_qua','bang_K.csv'));         % in K, K2 cho tung khop
bang = {}; ds = {'A','M','DAU_HOI'};
for c = 1:numel(ds)                                                  % 6-7. mo phong + do thi
    qd = doc_quy_dao(ds{c}); kq = cell(1,3);
    for m = 1:3, kq{m} = b6_mo_phong(p, tk, qd, m-1); end
    g = @(m) 100*(1 - kq{m}.rung_rms/kq{1}.rung_rms);
    fprintf('%-8s rung dau but RMS (mm): KHONG %.4f | LQR %.4f (giam %.1f%%) | LQG %.4f (giam %.1f%%) | u max LQG (buoc):', ds{c}, kq{1}.rung_rms, kq{2}.rung_rms, g(2), kq{3}.rung_rms, g(3));
    fprintf(' %d', max(abs(kq{3}.u_buoc))); fprintf('\n'); b7_ve_do_thi(kq, ds{c}, fullfile(tm,'ket_qua'));
    if c == 1, kqA = kq; end
end
qd = doc_quy_dao('DAU_HOI'); ten = {'khoi luong +25%','do cung -20%','tre +4 ms','tre K2-K5 = 19 ms (khai sai nhu ban C40)'};   % do ben
for i = 1:4
    pt = p; pt.kM = 1; pt.kK = 1; if i==1, pt.kM = 1.25; elseif i==2, pt.kK = 0.8; elseif i==3, pt.tre_ms = p.tre_ms + 4; else, pt.tre_ms = 19*ones(1,6); end
    r0 = b6_mo_phong(p,tk,qd,0,pt); r1 = b6_mo_phong(p,tk,qd,1,pt); r2 = b6_mo_phong(p,tk,qd,2,pt);
    fprintf('Kiem ben, dau hoi (%s): LQR giam %.1f%%, LQG giam %.1f%%\n', ten{i}, 100*(1-r1.rung_rms/r0.rung_rms), 100*(1-r2.rung_rms/r0.rung_rms));
end
b8_xuat_he_so(p, tk, fullfile(tm,'ket_qua','he_so_matlab.h'));       % 8. xuat he so
goc = fileparts(fileparts(tm)); h = fullfile(goc,'code','STM32','lqr_lqg_v461','Core','Inc','lqg_rung_khau_v461.h');   % 9. doi chieu firmware
if ~exist(h,'file'), h = fullfile(goc,'firmware_stm32_lqr_lqg','Core','Inc','lqg_rung_khau_v461.h'); end
if exist(h,'file')
    sai = b9_doi_chieu_firmware(p, tk, h); kl = 'KHOP'; if sai > 1e-3, kl = 'KHAC - chua cung bo he so'; end
    fprintf('Doi chieu firmware: lech lon nhat %.2e -> %s\n', sai, kl);
    b10_doi_chieu_u(kqA, fullfile(tm,'doi_chieu','u_ma_C_chu_A.csv')); % 10. u cua MATLAB so voi u ma C trong STM32
end
