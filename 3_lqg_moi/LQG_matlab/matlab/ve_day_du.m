function ve_day_du(p, kq, bu, ten, thu_muc)
% Bon hinh day du cho tung khop va dau but + bang rung_khau.csv. kq{1}: KHONG bu, kq{2}: LQG. bu: phan bu LQR nhin truoc (rad, n x 6, nhip 1 ms).
%   khau_rung_*.png  rung tung khau K1..K6 (5-40 Hz): KHONG va LQG
%   bu_rung_*.png    xung bu tung khop: LQR nhin truoc (tinh san) va xung them cua STM32
%   vao_ra_khop_*.png  DAU VAO (goc muon) va DAU RA (goc khau that) tung khop, kem sai lech
%   vao_ra_but_*.png   DAU VAO va DAU RA cua dau but theo X, Y, Z, kem sai lech
% Mo bang MATLAB co giao dien thi cac hinh hien len luon de phong to.
hien = 'off'; if usejava('desktop'), hien = 'on'; end
xam = [.55 .55 .55]; cam = [.85 .33 .10]; xanh = [.10 .45 .80]; nen = [.60 .76 .93]; t = kq{2}.t; b = kq{2}.but; ts = strrep(ten,'_',' '); do_ = 180/pi; K = kq{1}; G = kq{2};
r0 = 1e3*do_*sqrt(mean(K.rung_khau(b,:).^2,1)); r1 = 1e3*do_*sqrt(mean(G.rung_khau(b,:).^2,1));

f = khung(hien, ['Rung tung khau - ' ts]);                                                       % 1. rung tung khau
for j = 1:6
    subplot(3,2,j); hold on; grid on; plot(t, 1e3*do_*K.rung_khau(:,j), 'color', xam); plot(t, 1e3*do_*G.rung_khau(:,j), 'color', cam); xlim([0 t(end)]);
    title(sprintf('Khau %d: RMS %.2f -> %.2f (10^{-3} do), %s', j, r0(j), r1(j), giam(r0(j), r1(j)))); nhan(j, 5, 'Rung (10^{-3} do)'); if j == 1, chu_thich('KHONG bu','LQG'); end
end
luu(f, thu_muc, ['khau_rung_' ten], hien);

f = khung(hien, ['Bu rung tung khop - ' ts]); X = bu./repmat(p.dq, numel(t), 1);                   % 2. bu rung
for j = 1:6
    subplot(3,2,j); hold on; grid on; plot(t, X(:,j), 'color', xanh, 'linewidth', 1.2); plot(t, G.u_buoc(:,j), 'color', cam); xlim([0 t(end)]);
    title(sprintf('Khop %d: lon nhat LQR %.0f, STM32 %d xung', j, max(abs(X(:,j))), max(abs(G.u_buoc(:,j))))); nhan(j, 5, 'Xung bu'); if j == 1, chu_thich('LQR nhin truoc (tinh san)','STM32 them (Kalman + khu gon)'); end; if j == 6, ylim([-1 1]); end
end
luu(f, thu_muc, ['bu_rung_' ten], hien);

f = khung(hien, ['Dau vao - dau ra tung khop - ' ts]);                                           % 3. dau vao, dau ra tung khop
for j = 1:6
    subplot(6,2,2*j-1); hold on; grid on; plot(t, do_*G.q_muon(:,j), 'color', nen, 'linewidth', 4); plot(t, do_*G.q_that(:,j), 'color', cam); xlim([0 t(end)]); ylabel(sprintf('K%d (do)', j));
    if j == 1, title('Dau vao (goc muon) va dau ra (goc khau, LQG)'); chu_thich('Dau vao','Dau ra'); end; if j == 6, xlabel('t (s)'); end
    subplot(6,2,2*j); hold on; grid on; plot(t, 1e3*do_*K.q_khau(:,j), 'color', xam); plot(t, 1e3*do_*G.q_khau(:,j), 'color', cam); xlim([0 t(end)]); ylabel(sprintf('K%d (10^{-3} do)', j));
    if j == 1, title('Sai lech = dau ra - dau vao'); chu_thich('KHONG bu','LQG'); end; if j == 6, xlabel('t (s)'); end
end
luu(f, thu_muc, ['vao_ra_khop_' ten], hien);

f = khung(hien, ['Dau vao - dau ra dau but - ' ts]); c = 'XYZ'; i = (1:5:numel(t)).'; P = zeros(numel(i),3);     % 4. dau vao, dau ra dau but
for k = 1:numel(i), T = b2_dong_hoc(p, G.q_muon(i(k),:)); P(k,:) = 1e3*T(1:3,4,7).'; end
for j = 1:3
    subplot(3,2,2*j-1); hold on; grid on; plot(t(i), P(:,j), 'color', nen, 'linewidth', 4); plot(t(i), P(:,j) + G.e_mm(i,j), 'color', cam); xlim([0 t(end)]); ylabel([c(j) ' (mm)']);
    if j == 1, title('Dau vao (net muon) va dau ra (dau but, LQG)'); chu_thich('Dau vao','Dau ra'); end; if j == 3, xlabel('t (s)'); end
    subplot(3,2,2*j); hold on; grid on; plot(t, K.e_mm(:,j), 'color', xam); plot(t, G.e_mm(:,j), 'color', cam); xlim([0 t(end)]); ylabel(['Lech ' c(j) ' (mm)']);
    if j == 1, title('Sai lech dau but = dau ra - dau vao'); chu_thich('KHONG bu','LQG'); end; if j == 3, xlabel('t (s)'); end
end
luu(f, thu_muc, ['vao_ra_but_' ten], hien);

g = fopen(fullfile(thu_muc,'rung_khau.csv'),'w'); fprintf(g, 'khop,rung_KHONG_RMS_1e-3do,rung_LQG_RMS_1e-3do,giam_phan_tram,sai_lech_KHONG_RMS_1e-3do,sai_lech_LQG_RMS_1e-3do,bu_LQR_max_xung,bu_STM32_max_xung\n');
fprintf('Rung tung khau khi but tren giay, RMS 5-40 Hz (10^-3 do): KHONG -> LQG\n');
for j = 1:6
    e0 = 1e3*do_*sqrt(mean(K.q_khau(b,j).^2)); e1 = 1e3*do_*sqrt(mean(G.q_khau(b,j).^2)); fprintf(g, '%d,%.4f,%.4f,%.1f,%.4f,%.4f,%.1f,%d\n', j, r0(j), r1(j), 100*(1-r1(j)/max(r0(j),1e-12)), e0, e1, max(abs(X(:,j))), max(abs(G.u_buoc(:,j))));
    fprintf('  K%d: %6.2f -> %6.2f  (%s)\n', j, r0(j), r1(j), giam(r0(j), r1(j)));
end
fclose(g);
end

function s = giam(a, b)
if abs(b/max(a,1e-12)-1) < .005, s = 'khong doi'; elseif b <= a, s = sprintf('giam %.0f%%', 100*(1-b/max(a,1e-12))); else, s = sprintf('TANG %.0f%%', 100*(b/max(a,1e-12)-1)); end
end

function nhan(j, day, y)
if mod(j,2), ylabel(y); end; if j >= day, xlabel('t (s)'); end
end

function chu_thich(varargin)                             % chua cho trong phia tren de chu thich khong de len duong
y = ylim; ylim([y(1) y(2)+.45*(y(2)-y(1))]); legend(varargin{:}, 'orientation', 'horizontal', 'location', 'north');
end

function f = khung(hien, ten)
f = figure('visible',hien,'Name',ten,'color','w','position',[60 40 1300 900]);
end

function luu(f, d, ten, hien)
print(f, fullfile(d,[ten '.png']), '-dpng', '-r110'); if strcmp(hien,'off'), close(f); end
end
