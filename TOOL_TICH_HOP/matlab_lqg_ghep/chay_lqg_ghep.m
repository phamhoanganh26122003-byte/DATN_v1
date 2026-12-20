%% CHAY_LQG_GHEP  Xem truoc ket qua LQG ghep 6 khop (chi phan hoi 6 encoder) tren MATLAB.
%  20/12/2026 - Claude. Mo phong, chua phai robot that. Khong mo COM, khong nap firmware.
%  Du lieu: du_lieu_lqg_ghep.mat (sinh boi scripts_claude/xuat_du_lieu_matlab_lqg_ghep.py).
%  Che do so sanh: KHONG (khong dieu khien) va LQG_GHEP (moi). Giam rung = 100*(1 - LQG/KHONG).
clear; clc; close all;
if exist('OCTAVE_VERSION', 'builtin'), pkg load signal; end
thu_muc = fileparts(mfilename('fullpath')); cd(thu_muc);

%% ----- Tuy chon -----
CHU_XEM_CHI_TIET = 'H';          % chu ve do thi chi tiet
CHAY_34_CHU      = true;         % bang + bieu do 34 chu (truong hop chuan), ~1-3 phut
CHAY_5_TRUONG_HOP = false;       % them m1.2, m0.8, k0.8, k1.25 cho 34 chu (lau gap 5)
TAU_KIEU = 'firmware';           % 'firmware' (M0,G0 tu the thiet ke, nhu STM32) | 'nha_may'

D = load('du_lieu_lqg_ghep.mat');
hs = D.hs; lqg = D.lqg; chu = D.chu; if ~iscell(chu), chu = num2cell(chu); end
ten = cellfun(@(c) strtrim(char(c.ten)), chu, 'UniformOutput', false);
fprintf('LQG ghep: rw = %g, tu the thiet ke (do) = %s\n', lqg.rw, mat2str(lqg.q_thiet_ke_deg, 4));

%% ----- 1. Chi tiet 1 chu -----
ic = find(strcmp(ten, CHU_XEM_CHI_TIET), 1); c = chu{ic}; th = c.th.nom;
tic; k0 = mo_phong_lqg_ghep(c, th, lqg, hs, 'KHONG', TAU_KIEU); k1 = mo_phong_lqg_ghep(c, th, lqg, hs, 'LQG_GHEP', TAU_KIEU); toc
m0 = chi_so_rung(k0); m1 = chi_so_rung(k1);
fprintf('\nChu %s (danh nghia):\n', ten{ic});
fprintf('  Rung dau but >5 Hz : %.4f -> %.4f mm  (giam %.1f %%)\n', m0.rung_TCP_mm, m1.rung_TCP_mm, 100*(1-m1.rung_TCP_mm/m0.rung_TCP_mm));
fprintf('  Rung encoder 5-40Hz: %.4f -> %.4f mrad (giam %.1f %%)\n', m0.rung_enc_mrad, m1.rung_enc_mrad, 100*(1-m1.rung_enc_mrad/m0.rung_enc_mrad));
fprintf('  TCP RMS            : %.4f -> %.4f mm  (giam %.1f %%)\n', m0.TCP_RMS_mm, m1.TCP_RMS_mm, 100*(1-m1.TCP_RMS_mm/m0.TCP_RMS_mm));
fprintf('  TCP max            : %.4f -> %.4f mm  (giam %.1f %%)\n', m0.TCP_max_mm, m1.TCP_max_mm, 100*(1-m1.TCP_max_mm/m0.TCP_max_mm));
fprintf('  So lan tu ngat (anh B): %d\n', k1.so_lan_tu_ngat);

f1 = figure('Name', ['Chu ' ten{ic} ' - sai so dau but'], 'Color', 'w');
subplot(2,1,1); plot(k0.t, m0.en, 'Color', [0.6 0.6 0.6]); hold on; plot(k1.t, m1.en, 'b');
ylabel('|e_{TCP}| (mm)'); legend('KHONG', 'LQG ghep'); grid on; title(['Chu ' ten{ic} ': sai so dau but']);
subplot(2,1,2); plot(k0.t, sqrt(sum(m0.eh.^2,2)), 'Color', [0.6 0.6 0.6]); hold on; plot(k1.t, sqrt(sum(m1.eh.^2,2)), 'r');
ylabel('rung >5 Hz (mm)'); xlabel('t (s)'); legend('KHONG', 'LQG ghep'); grid on; title('Thanh phan rung dau but (loc thong cao 5 Hz)');

f2 = figure('Name', ['Chu ' ten{ic} ' - rung do bang 6 encoder'], 'Color', 'w');
for j = 1:6
    subplot(3,2,j); plot(k0.t, m0.eqf(:,j)*1e3, 'Color', [0.6 0.6 0.6]); hold on; plot(k1.t, m1.eqf(:,j)*1e3, 'm');
    title(sprintf('J%d: %.3f -> %.3f mrad', j, m0.rung_enc_khop_mrad(j), m1.rung_enc_khop_mrad(j))); grid on;
    if j >= 5, xlabel('t (s)'); end; ylabel('e_q 5-40 Hz (mrad)');
end
legend('KHONG', 'LQG ghep');
f3 = figure('Name', ['Chu ' ten{ic} ' - xung bu LQG'], 'Color', 'w');
plot(k1.t, k1.xung_bu(:,1:5)); grid on; xlabel('t (s)'); ylabel('xung bu (buoc)'); legend('J1','J2','J3','J4','J5');
title('Xung bu thuc phat ra (sau gioi han anh B)');

%% ----- 2. 34 chu -----
if CHAY_34_CHU
    th_ten = {'nom'}; if CHAY_5_TRUONG_HOP, th_ten = {'nom','m1_2','m0_8','k0_8','k1_25'}; end
    KQ = nan(numel(chu), numel(th_ten), 4);   % giam rung TCP, giam rung encoder, giam TCP RMS, tu ngat
    for ih = 1:numel(th_ten)
        for i = 1:numel(chu)
            thi = chu{i}.th.(th_ten{ih});
            a0 = chi_so_rung(mo_phong_lqg_ghep(chu{i}, thi, lqg, hs, 'KHONG', TAU_KIEU));
            r1 = mo_phong_lqg_ghep(chu{i}, thi, lqg, hs, 'LQG_GHEP', TAU_KIEU); a1 = chi_so_rung(r1);
            KQ(i, ih, :) = [100*(1-a1.rung_TCP_mm/a0.rung_TCP_mm), 100*(1-a1.rung_enc_mrad/a0.rung_enc_mrad), ...
                            100*(1-a1.TCP_RMS_mm/a0.TCP_RMS_mm), r1.so_lan_tu_ngat];
            fprintf('%-10s %-6s  rung dau but %6.1f %%  rung encoder %6.1f %%  TCP RMS %6.1f %%  tu ngat %d\n', ...
                    ten{i}, th_ten{ih}, KQ(i, ih, 1), KQ(i, ih, 2), KQ(i, ih, 3), KQ(i, ih, 4));
        end
        fprintf('== %s: rung dau but TB %.1f %% (min %.1f), rung encoder TB %.1f %% (min %.1f), >=60%%: %d/%d chu\n', ...
            th_ten{ih}, mean(KQ(:,ih,1)), min(KQ(:,ih,1)), mean(KQ(:,ih,2)), min(KQ(:,ih,2)), sum(KQ(:,ih,1) >= 60), numel(chu));
    end
    f4 = figure('Name', '34 chu - giam rung LQG ghep', 'Color', 'w');
    bar([KQ(:,1,1), KQ(:,1,2)]); hold on; line([0 numel(chu)+1], [60 60], 'Color', 'r', 'LineStyle', '--', 'LineWidth', 1.5);
    set(gca, 'XTick', 1:numel(chu), 'XTickLabel', ten, 'XTickLabelRotation', 60, 'FontSize', 8); grid on;
    ylabel('% giam so voi KHONG'); legend('rung dau but >5 Hz', 'rung do bang encoder 5-40 Hz', 'nguong 60 %', 'Location', 'southoutside');
    title('LQG ghep 6 khop - truong hop danh nghia (mo phong)');
    % doi chieu voi Python
    if isfield(D, 'python_ref') && isfield(D.python_ref, 'ky_tu')
        pr = D.python_ref; kt = cellstr(pr.ky_tu); cd_ = cellstr(pr.che_do); thh = cellstr(pr.truong_hop);
        dlt = nan(numel(chu), 1);
        for i = 1:numel(chu)
            j = find(strcmp(strtrim(kt), ten{i}) & strcmp(strtrim(cd_), 'LQG_ghep') & strcmp(strtrim(thh), 'nom'), 1);
            if ~isempty(j), dlt(i) = KQ(i,1,1) - pr.giam_rung_TCP(j); end
        end
        fprintf('Doi chieu Python (rung dau but, danh nghia): lech lon nhat %.2f diem %% (tau Python = nha_may, MATLAB = %s)\n', max(abs(dlt)), TAU_KIEU);
    end
    save('ket_qua_matlab_lqg_ghep.mat', 'KQ', 'ten', 'th_ten');
end
