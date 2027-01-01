function kq = CHAY_SIMULINK(tep, che_do, T_dung, v2)
% CHAY_SIMULINK - robot Simscape Multibody (CAD that, phi tuyen) + LQR/LQG C54 voi quy dao BAT KY. Can Simulink, Simscape, Simscape Multibody.
%   CHAY_SIMULINK                                     chon file quy dao, chay KHONG va LQG
%   CHAY_SIMULINK('..\quy_dao\DAU_HOI.csv', 2)        chi LQG (0 KHONG, 1 LQR, 2 LQG)
%   CHAY_SIMULINK('..\quy_dao\acinsxu.xlsx', 2, 20)   chi 20 s dau (chuoi dai chay lau)
%   CHAY_SIMULINK('', 'xem')                          CHI MO MO HINH de xem so do khoi va robot 3D, khong chay mo phong (bam Run o DUNG_MO_HINH.m cung vay)
% Bo dieu khien trong mo hinh la LQG C54 (truoc 26/12/2026), KHONG phai LQG dang nap tren robot. LQG hien nay: ..\CHAY_QUY_DAO.m
% Lan dau tu dung robot_c54_lqg.slx. Sau khi chay, mo hinh va Mechanics Explorer con mo: bam Run de xem lai.
tm = fileparts(mfilename('fullpath')); addpath(fileparts(tm), tm);
xem = nargin > 1 && ischar(che_do) && strcmpi(che_do, 'xem'); if xem, che_do = []; if isempty(tep), tep = fullfile(fileparts(tm),'quy_dao','DAU_HOI.csv'); end; end      % xem: lay quy dao mau ngan de co du bien cho mo hinh
if nargin < 1 || isempty(tep), [f,d] = uigetfile({'*.xlsx;*.xls;*.csv','Quy dao'}, 'Chon file quy dao', fullfile(fileparts(tm),'quy_dao')); if isequal(f,0), kq = []; return; end; tep = fullfile(d,f); end
if ~xem && (nargin < 2 || isempty(che_do)), che_do = [0 2]; end
can = {'simulink','Simulink'; 'nesl_utility','Simscape'; 'sm_lib','Simscape Multibody'}; thieu = can(cellfun(@(x) exist(x,'file') == 0 && exist(x) == 0, can(:,1)), 2); assert(isempty(thieu), 'MATLAB nay chua cai: %s. Vao Home > Add-Ons de cai.', strjoin(thieu(:).', ', '));
if nargin < 4 || isempty(v2), v2 = fullfile(tm,'co_cau_robot'); end
if ~exist(fullfile(v2,'cad','robot_v2_DataFile.m'),'file'), v2 = uigetdir('','Chon thu muc co_cau_robot (co cad, model, controller)'); assert(ischar(v2), 'Can thu muc co_cau_robot de lay mo hinh CAD.'); end
addpath(fullfile(v2,'cad'), fullfile(v2,'controller'));
p = b1_tham_so_robot();
p.rw = [2 1 0.8 1.5 1 1]; p.q_load = 1.0; p.q_motor = 1e-3; p.he_so_tau = [0.4 0.9 0.8 0.6 0.8 0]; p.w_luc = 0.01; p.he_so_hc = 0.25;      % trong so LQG C54 (23/12/2026); b1 khong con giu tu 28/12 nen dat ngay day
s = b3_mo_hinh_ghep(p, p.q_tk); [K,~,KT] = b4_thiet_ke_lqr(p, s); [L,K2,dref,dm] = b5_thiet_ke_kalman(p, s, K);
qd = nap_quy_dao(p, tep); t = qd.t; n = numel(t); T = t(end); if nargin > 2 && ~isempty(T_dung), T = min(T, T_dung); end
v = zeros(n,6); a = v; for j = 1:6, v(:,j) = gradient(qd.q(:,j), p.Ts); a(:,j) = gradient(v(:,j), p.Ts); end; dqr = qd.q - repmat(qd.q(1,:),n,1);
tau = -(a*s.M.' + v.*repmat(p.b,n,1) + dqr*p.G_tt.' + p.he_so_ma_sat*repmat(p.fc,n,1).*tanh(v/0.02));
% Goc khop cua mo hinh CAD va trong luc ban dau (khoi luong CAD cua ban v2)
P = robot_params_v2; [~, G0] = compute_robot_M_G(qd.q(1,:).', P); evalin('base', sprintf('run(''%s'');', fullfile(v2,'cad','robot_v2_DataFile.m'))); smi = evalin('base','smiData');
mau = {'de_robot','hop_so_khau_2','hop_so_khau_3','hop_so_khau_4','hop_so_khau_5','dc_khau_6'}; so = zeros(6,1); q0 = zeros(6,1);
for j = 1:6
    i = find(arrayfun(@(r) ~isempty(strfind(char(r.ID), mau{j})), smi.RevoluteJoint)); assert(numel(i) == 1, 'Khong xac dinh duoc khop K%d trong CAD', j); %#ok<STREMP>
    so(j) = i; q0(j) = smi.RevoluteJoint(i).Rz.Pos + (qd.q(1,j) - P.q_dh_cad0_rad(j))*180/pi;
end
g = struct('K',K,'K2',K2,'KT',KT,'L',L,'C',s.C,'Aa',s.Aa,'Ba',s.Ba,'Ea',s.Ea,'dq',p.dq,'umax',p.u_max,'rate',p.u_toc_do,'hyst',p.hyst,'lam',1-exp(-2*pi*p.loc_cham_hz*p.Ts),'Ts',p.Ts,'dref',dref,'dm',dm, ...
    'wn',p.wn,'zz',p.zz,'Jm',p.Jm,'lech0',G0(:)./p.kk(:),'G0',G0(:),'q_sim0',q0*pi/180,'q_sim0_do',q0,'kk',p.kk,'cc',p.cc,'b',p.b,'fc',p.fc,'tre_tinh',p.tre_tinh_toan_s,'T',T,'joint_smi_idx',so, ...
    'ts_q',timeseries(dqr,t),'ts_v',timeseries(v,t),'ts_a',timeseries(a,t),'ts_tau',timeseries(tau,t),'ts_nhieu',timeseries(zeros(n,6),t),'che_do',2);
ten = fieldnames(g); for i = 1:numel(ten), assignin('base', [ten{i} '_c54'], g.(ten{i})); end
m = 'robot_c54_lqg'; if ~exist(fullfile(tm,[m '.slx']),'file'), DUNG_MO_HINH(v2); end
load_system(fullfile(tm,[m '.slx']));
if xem
    open_system(m); fprintf('Da mo %s.slx. Dang cap nhat de hien robot trong Mechanics Explorer...\n', m); set_param(m, 'SimulationCommand', 'update');
    fprintf('Xong. Bam Run trong cua so Simulink de chay %.1f s voi %s.\n', T, qd.ten); kq = []; return
end
nhan = {'KHONG','LQR','LQG'}; kq = struct(); f = figure('Name',['Simscape - ' qd.ten],'color','w'); hold on; grid on;
for i = 1:numel(che_do)
    assignin('base','che_do_c54',che_do(i)); fprintf('Dang chay Simscape %s, %.1f s ... ', nhan{che_do(i)+1}, T); tic; o = sim(m); fprintf('xong sau %.0f s\n', toc);
    tg = t(t <= T + 1e-9); ql = lay(o.get('log_goc_khau'), tg) - repmat(q0.'*pi/180, numel(tg), 1) + repmat(qd.q(1,:), numel(tg), 1); e = zeros(numel(tg),3);
    for k = 1:numel(tg), T1 = b2_dong_hoc(p, ql(k,:)); T0 = b2_dong_hoc(p, qd.q(k,:)); e(k,:) = 1000*(T1(1:3,4,7) - T0(1:3,4,7)).'; end
    h = loc_cao(e, 5, p.Ts); b = qd.but(1:numel(tg)); if ~any(b), b(:) = true; end
    r = struct('t',tg,'e_mm',e,'rung_mm',h,'q_khau',ql - qd.q(1:numel(tg),:),'rung_rms',sqrt(mean(sum(h(b,:).^2,2))),'sai_lech_rms',sqrt(mean(sum(e(b,:).^2,2))),'u_buoc',lay(o.get('log_xung_bu'), tg)); kq.(nhan{che_do(i)+1}) = r;
    fprintf('  %-5s rung RMS %.4f mm | tong sai lech RMS %.4f mm | u max K1..K6:%s\n', nhan{che_do(i)+1}, r.rung_rms, r.sai_lech_rms, sprintf(' %d', max(abs(r.u_buoc)))); plot(tg, sqrt(sum(h.^2,2)));
end
legend(nhan{che_do+1}); xlabel('t (s)'); ylabel('Rung dau but > 5 Hz (mm)'); title(['Mo phong Simscape - ' strrep(qd.ten,'_',' ')]); open_system(m);
end

function X = lay(ts, t)
D = squeeze(ts.Data); if size(D,1) ~= numel(ts.Time), D = D.'; end; [u,i] = unique(ts.Time,'last'); X = interp1(u, D(i,:), t, 'previous', 'extrap');
end

function y = loc_cao(x, fc, Ts)
w = tan(pi*fc*Ts); c = 1/(1 + sqrt(2)*w + w^2); b = c*[1 -2 1]; a = [1 2*c*(w^2-1) c*(1 - sqrt(2)*w + w^2)]; y = flipud(filter(b, a, flipud(filter(b, a, x))));
end
