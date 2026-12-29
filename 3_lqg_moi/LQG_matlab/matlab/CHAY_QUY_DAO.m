function kq = CHAY_QUY_DAO(tep, tc)
% CHAY_QUY_DAO - mo phong KHONG bu / LQG voi quy dao BAT KY, kem robot 3D.
%   LQG = LQR nhin truoc cho ca bai (lqr_nhin_truoc.m) + LQG phan lech khop 2,4 + khu gon khop 1,5 (stm32_lqg.m), nhu tool va firmware DATN_v1 hien nay.
%   CHAY_QUY_DAO                      bam Run: hien hop chon file Excel/CSV
%   CHAY_QUY_DAO('C:\...\chu.xlsx')   chay thang mot file
%   CHAY_QUY_DAO('tron.csv', struct('v_mm_s',50,'a_mm_s2',300,'muot_ms',20))   doi toc do cho file chi co XYZ
% Dinh dang file: xem dau nap_quy_dao.m. Anh va bang ra o ket_qua\<ten file>\ (chay lai cung file thi ghi de).
tm = fileparts(mfilename('fullpath')); addpath(tm);
if nargin < 1 || isempty(tep)
    [f, d] = uigetfile({'*.xlsx;*.xls;*.csv','Quy dao (Excel, CSV)'}, 'Chon file quy dao', fullfile(tm,'quy_dao')); if isequal(f,0), kq = {}; return; end; tep = fullfile(d,f);
end
if nargin < 2, tc = struct(); end
p = b1_tham_so_robot(); so = load(fullfile(tm,'lqg_moi_so_lieu.mat'));
qd = nap_quy_dao(p, tep, tc); ra = fullfile(tm,'ket_qua',qd.ten); if ~exist(ra,'dir'), mkdir(ra); end
gh = [6 25 30 30 29 4]; muc = [1 .8 .65 .5 .4]; dat = false;                                          % gioi han gia toc dong co (vong/s2) cua tool; muc: phan de cho quy dao goc, con lai cho phan bu
for i = 1:numel(muc)
    [L0, cham] = nut_20ms(p, qd, gh*muc(i), 7.8*min(1,muc(i)+.1)); if isempty(L0), continue; end
    [b, tt] = lqr_nhin_truoc(p, so, L0.t, L0.q, L0.qm, L0.but);                                     % phan 1: bu tinh truoc cho ca bai
    lech = 0; for k = find(L0.but(:) > .5).', T1 = b2_dong_hoc(p,L0.q(k,:)+b(k,:)); T0 = b2_dong_hoc(p,L0.q(k,:)); lech = max(lech, max(abs(T1(1:3,4,7)-T0(1:3,4,7)))*1000); end
    vuon = lech > .9; if vuon, [b, tt] = lqr_nhin_truoc(p, so, L0.t, L0.q, L0.qm, L0.but, struct('mu',.02)); end
    dat = all(tt.a <= gh) && all(tt.v <= 7.8); if dat, break; end
end
assert(dat, 'Khong bu duoc trong gioi han dong co, hay giam toc do quy dao.');
fprintf('Quy dao %s: %.2f s, ha but %.0f%% thoi gian\n', qd.ten, L0.t(end), 100*mean(L0.but)); for i = 1:numel(qd.ghi_chu), fprintf('  - %s\n', qd.ghi_chu{i}); end
if cham > 1.0005, fprintf('  - vai cho vuot gioi han gia toc/toc do dong co -> chay cham lai tai do, ca bai dai them %.1f%%\n', 100*(cham-1)); end
if vuon, fprintf('  - tay vuon xa: chi bu phan rung (mu = 0,02), nhu tool\n'); end
[L0.n, L0.vr] = tron_nut(p, L0.t, L0.q, L0.qm, L0.but, 'thuong');
L = L0; L.q = L0.q + b; [L.n, L.vr, cach] = tron_nut(p, L.t, L.q, L.qm, L.but, 'it_rung'); fprintf('LQR nhin truoc: bu lon nhat K1..K5 (xung):%s | gia toc (vong/s2):%s\nDoi ra xung: %s\n', sprintf(' %.0f', tt.bu_max_xung(1:5)), sprintf(' %.1f', tt.a(1:5)), cach);
ten = {'KHONG','LQG'}; lich = {L0, L}; kq = cell(1,2); f = fopen(fullfile(ra,'bang.csv'),'w'); fprintf(f,'che_do,rung_5_40Hz_RMS_mm,rung_dinh_mm,sai_lech_RMS_mm,giam_rung_phan_tram,u_max_buoc\n');
for m = 1:2
    r = mo_phong_lqg_moi(p, so, lich{m}, m == 2); kq{m} = r; dinh = max(sqrt(sum(r.rung_mm(r.but,:).^2,2))); giam = 100*(1 - r.rung_rms/kq{1}.rung_rms);
    fprintf('%-8s rung 5-40 Hz RMS %.4f mm (giam %5.1f%%) | dinh %.4f mm | tong sai lech RMS %.4f mm | xung bu STM32 max K1..K6:%s\n', ten{m}, r.rung_rms, giam, dinh, r.lech_rms, sprintf(' %d', max(abs(r.u_buoc))));
    fprintf(f,'%s,%.6f,%.6f,%.6f,%.2f,%d\n', ten{m}, r.rung_rms, dinh, r.lech_rms, giam, max(abs(r.u_buoc(:)))); if r.canh, fprintf('  CANH BAO: phan canh dao dong da tat phan phan hoi encoder.\n'); end
end
fclose(f); qv = struct('ten',qd.ten,'q',kq{2}.q_muon,'but',kq{2}.but); b7_ve_do_thi(kq, qd.ten, ra, ten); ve_day_du(p, kq, interp1(L.t(:), b, min(kq{2}.t, L.t(end)), 'pchip'), qd.ten, ra); ve_net_chu(p, qv, kq, fullfile(ra,['net_' qd.ten '.png'])); xem_robot_3d(p, qv, kq{2}, 1, fullfile(ra,['robot_3d_' qd.ten '.png']));
fprintf('Ket qua (MO PHONG, khong co nhieu dong co do that) da luu: %s\n', ra);
if usejava('desktop'), xem_robot_3d(p, qv, kq{2}, 1); end    % hoat hinh 3D
end

function [L, cham] = nut_20ms(p, qd, gh, vh)
% Dua ve nut 20 ms nhu tool. Cho nao vuot gh (vong/s2) hay vh (vong/s) thi keo dan thoi gian quanh cho do (0,3 s), hinh net giu nguyen. L = [] neu khong duoc.
Q = qd.q; t = qd.t; tm = t; n = numel(t); w = exp(-(-450:450).'.^2/(2*150^2)); w = w/sum(w); L = [];
for lan = 1:25
    T = ceil(tm(end)/.02 - 1e-6)*.02; tn = (0:round(T/.02)).'*.02; to = interp1(tm, t, min(tn,tm(end)), 'pchip'); q = interp1(t, Q, to, 'spline'); pp = spline(tn.', [zeros(1,6); q./p.dq/4000; zeros(1,6)].'); [br,co,~,~,d] = unmkpp(pp); g = min(tm,T).';
    v = abs(ppval(mkpp(br,[3*co(:,1) 2*co(:,2) co(:,3)],d),g)).'; a = abs(ppval(mkpp(br,[6*co(:,1) 2*co(:,2)],d),g)).'; h = max([sqrt(a./gh), v/vh], [], 2); if max(h) <= 1, break; end
    h = max(1, h*1.01); m = h; for k = 1:300, if k > 1 && mod(k,10), continue; end; m(1+k:n) = max(m(1+k:n), h(1:n-k)); m(1:n-k) = max(m(1:n-k), h(1+k:n)); end       % gian ra 0,3 s hai ben roi lam tron
    m = conv([m(1)*ones(450,1); m; m(end)*ones(450,1)], w, 'valid'); dt = diff(tm).*(m(1:end-1)+m(2:end))/2; tm = [0; cumsum(dt)];
end
cham = tm(end)/t(end); if max(h) > 1, return; end
L = struct('t',tn,'q',q,'qm',q,'but',interp1(t, double(qd.but), to, 'nearest'));
end

function ve_net_chu(p, qd, kq, tep)
% Net chu tren giay: dat, KHONG, LQG; do lech phong dai 50 lan de mat thay duoc
pd = 50; n = size(qd.q,1); i = 1:10:n; X = nan(numel(i),3); for k = 1:numel(i), if qd.but(i(k)), T = b2_dong_hoc(p, qd.q(i(k),:)); X(k,:) = 1000*T(1:3,4,7).'; end; end
f = figure('visible','off','position',[100 100 1100 700],'color','w'); mau = {[0.55 0.55 0.55],[0.85 0.33 0.10]}; hold on;
plot(-X(:,2), X(:,1), 'k-', 'linewidth', 1.5); for m = 1:2, E = kq{m}.e_mm(i,:); plot(-(X(:,2)+pd*E(:,2)), X(:,1)+pd*E(:,1), 'color', mau{m}); end
axis equal; grid on; xlabel('-Y (mm)'); ylabel('X (mm)'); legend('Dat','KHONG','LQG'); title(sprintf('Mo phong - net but %s, do lech phong dai %d lan', strrep(qd.ten,'_',' '), pd)); print(f, tep, '-dpng', '-r110'); close(f);
end
