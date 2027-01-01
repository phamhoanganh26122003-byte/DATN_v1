function [s, hold_] = stm32_lqg(varargin)
% Luat dieu khien STM32, 1 ms/lan, CHI doc encoder. Chuyen tung dong tu 4_stm32/firmware_stm32_khu_gon/Core: Src/lqg_rung_khau_v461.c, Inc/lqg_phan_lech_v461.h (so thuc 64 bit thay vi 32 bit).
% Bo LQG nhu LQG_PHAN_LECH_BAT trong lenh17_config.h: p.bo_lqg = 1 (mac dinh, C116): Kalman + LQR rieng cho du 6 khop, khop 1 va 5 giu them phan khu gon. p.bo_lqg = 0: Kalman khop 2, khu gon khop 1, 4, 5.
% K, L doc thang tu Inc/lqg_phan_lech_he_so.h, nen doi he so bang tool thi MATLAB doi theo.
%   s = stm32_lqg(p, mh, so)                     khoi tao, mh = b3_mo_hinh_ghep(p, p.q_tk) (bo dem vong 64 ms nhu STM32)
%   [s, xung] = stm32_lqg(s, e, xr, v, a, X)     moi 1 ms: e = encoder - duong lenh (xung); xr, v, a: duong lenh (xung ke tu dau bai, xung/s, xung/s2); X: vi tri lenh tuyet doi (xung)
%   s = stm32_lqg(s, inj)                        sau khi biet xung bu THUC phat
if nargin == 3, s = khoi_tao(varargin{:}); elseif nargin == 6, [s, hold_] = cap_nhat(varargin{:}); else, s = du_doan(varargin{:}); end
end

function s = khoi_tao(p, mh, so)
s.dq = p.dq; s.AA = mh.Aa(1:24,1:30); s.BA = mh.Ba(1:24,:); s.EA = mh.Ea(1:24,:); s.M0 = mh.M; s.G0 = p.G_tt; s.b = p.b; s.fc = p.he_so_ma_sat*p.fc; s.dref = round(p.tre_ms); s.dm = max(0, round(p.tre_ms - 2e3*p.zz./p.wn));      % dm: da tru phan tre driver co san trong mo hinh
s.umax = p.u_max; s.umax(6) = 5; s.rate = p.u_toc_do; s.hyst = p.hyst; s.loc = 1 - exp(-2*pi*p.loc_cham_hz*p.Ts);
s.xh = zeros(36,1); s.xe = zeros(12,1); s.qr = zeros(64,6); s.xm = zeros(64,6); z6 = zeros(1,6); s.cham = z6; s.u = z6; s.hold = z6; s.k = 0; s.tau = z6; s.cl = z6; s.cn = z6; s.tat = 0; s.w = 1;
% Kalman [lech d, van toc lech v] cua dong co: nhieu do = luong tu encoder 1/can(12) xung, nhieu gia toc 7e4 xung/s2; LQR tung khop u = -0,5*(d + 3 ms*v), chi khop 2 (khop 3 tat tu 29/12, C104)
s.kl = kalman_lech(1/sqrt(12), 7e4); s.G = [0 .5 0 0 0 0]; s.ms_b = [so.ND_ms_b 0]; s.ms_xs = [so.ND_ms_xs 1]; s.msz = z6; s.msv = zeros(64,6); s.X = zeros(64,6);
s.g4 = struct('a',[0 0],'b',[0 0],'hp',0,'ud',zeros(64,1),'uap',0);                                              % khu gon khop 4: chu ky 80 va 40 xung, hoc LMS
s.m1 = struct('hp',zeros(8,2),'R',zeros(7),'r',zeros(7,1),'t',zeros(7,1),'w',zeros(64,1),'x',zeros(64,1),'le',0,'v',0,'g',0,'du',0,'y0',0,'h',0,'nen',0);
s.g5 = struct('hp',zeros(6,2),'R',zeros(5),'r',zeros(5,1),'t',zeros(1,4),'le',0,'v',0,'g',0,'du',0,'u',zeros(64,1),'h',0,'nen',0);
s.inj = z6; s.cat = 0; s.bo = 1; if isfield(p,'bo_lqg'), s.bo = p.bo_lqg; end
if s.bo
    [s.hs, s.pl] = doc_he_so(); tr = struct('x',zeros(9,1),'P',diag([1 4*ones(1,6) .1 .1]),'vd',0,'lx',[0;0],'lu',[0;0],'X0',0,'u',zeros(8,1),'uo',zeros(8,1),'cu',zeros(8,1),'nl',0,'hp',[0 0],'tran',0,'buoc',0,'h',0,'vao',0,'cx',[0 0],'lz',[0 0],'lac',0,'dem',0,'dem_lac',0,'dau',0,'cat',0);
    for j = 1:6, for f = fieldnames(tr).', s.pl(j).(f{1}) = tr.(f{1}); end; end
end
end

function [o, c] = doc_he_so()                            % K, L dang dung: doc file .h cua firmware trong cung kho
d = fileparts(mfilename('fullpath')); f = '';
for i = 1:4, d = fileparts(d); t = fullfile(d,'4_stm32','firmware_stm32_khu_gon','Core','Inc','lqg_phan_lech_he_so.h'); if exist(t,'file') == 2, f = t; break; end; end
assert(~isempty(f), 'Khong thay 4_stm32/firmware_stm32_khu_gon/Core/Inc/lqg_phan_lech_he_so.h. De nguyen LQG_matlab trong kho DATN_v1 roi chay lai.');
x = regexprep(fileread(f),'/\*.*?\*/',''); so = @(y) sscanf(regexprep(regexprep(y,'(?<=[\d.])[uf]',''),'[{},\s]+',' '),'%f').'; lay = @(t) so(char(regexp(x,[t '\s*=\s*\{(.*?)\};'],'tokens','once')));
o = struct('AN',reshape(lay('LQGL_AN\[4\]'),2,2).','FL',reshape(lay('LQGL_FL\[4\]'),2,2).','CHAN',lay('LQGL_CHAN1\[5\]')); v = lay('LQGL_HS\[6\]');
ten = {'bat',1;'gon',1;'giu',1;'loc',1;'tre',1;'dc',1;'le',1;'dl',1;'kf',4;'w2',3;'vv',1;'kd',1;'kv',1;'kp',2;'ku',8;'v_max',1;'u_max',1;'nguong',1;'chet',1};      % dung thu tu cua lqgl_hs_t
n = sum([ten{:,2}]); assert(numel(v) == 6*n && numel(o.CHAN) == 5, 'Khong doc duoc %s: cau truc lqgl_hs_t da doi, sua danh sach ten trong stm32_lqg.m.', f);
H = reshape(v,n,6).'; for j = 1:6, k = 0; for i = 1:size(ten,1), c(j).(ten{i,1}) = H(j,k+(1:ten{i,2})); k = k + ten{i,2}; end; end
end

function [k, ra] = phan_lech(k, o, j, vao, yc, e, X)     % LQG phan lech, khop j, 1 ms (lqg_phan_lech_v461.h). y = d + gon + n (rung rieng 110 Hz) + dap ung cua u
kep = @(x,g) min(max(x,-g),g); if ~k.giu, vao = 0; end; if ~k.bat, ra = vao; return; end
e = kep(e,20000); if ~k.dau, k.dau = 1; k.x(1) = e; k.vao = vao; k.X0 = X; k.cu(:) = X; ra = vao; return; end
k.cu = [X; k.cu(1:7)];
if k.loc, k.lx = o.FL*[k.lx(1) - (X - k.X0); k.lx(2)]; y = e - k.lx(1);                       % driver khop 1, 6 loc lenh bac hai: do cham nay la binh thuong, tru ra
else, y = e + (X - k.cu(k.dc+1))*(1-k.dl) + (X - k.cu(k.dc+2))*k.dl; end
k.X0 = X; v = .25*(X - k.cu(5)); av = abs(v); k.u = [yc - k.vao; k.u(1:7)]; k.vao = vao;
if k.loc, k.lu = [k.u(1); 0] + o.FL*[k.lu(1) - k.u(1); k.lu(2)]; uT = k.lu(1); else, uT = k.u(k.tre)*(1-k.le) + k.u(k.tre+1)*k.le; end
if k.gon                                                 % Kalman co gon 80, 40, 20 xung: C doi theo vi tri truc nen tinh lai do loi moi nhip
    C = [1; cs(rem(X,80) + e, k.gon); 1; 0]; nu = y - uT - C.'*k.x; if ~(av > .03 && av < 3.2), C(2:7) = 0; end
    Pc = k.P*C; S = k.vv + C.'*Pc; k.x = k.x + Pc/S*nu; P = k.P - Pc*Pc.'/S; A = eye(9); A(8:9,8:9) = o.AN; P = A*P*A.'; P(9,9) = P(9,9) + k.w2(3); P(1,1) = P(1,1) + k.w2(1); for i = 2:7, P(i,i) = min(P(i,i) + k.w2(2), 4); end; k.P = (P + P.')/2;
else, nu = y - uT - k.x(1) - k.x(8); k.x([1 8 9]) = k.x([1 8 9]) + k.kf([1 3 4]).'*nu; k.vd = k.vd + k.kf(2)*nu; end
du = -k.kd*k.x(1) - k.kv*k.vd; if k.loc, du = du - k.ku(1)*k.uo(1) - k.kp*k.lu; else, du = du - k.ku(1:k.tre+1)*k.uo(1:k.tre+1); end
ud = kep(k.uo(1) + kep(du,k.v_max), k.u_max); k.uo = [ud; k.uo(1:7)]; ut = ud;
if j == 1, c = o.CHAN; ut = c(1)*ud + k.cx(1); k.cx = [c(2)*ud - c(4)*ut + k.cx(2), c(3)*ud - c(5)*ut]; end       % khop 1: chan dai canh tay lac
if k.gon, m = min(max(([3.2 1.7 .9] - av).*[1.6 2.5 5],0),1); if k.gon == 1, m(:) = m(1); end; ut = ut - kep((cs(rem(X,80) + .8*v, k.gon).*k.x(2:7)).'*kron(m.',[1;1]), 8); end
k.x(8:9) = o.AN*k.x(8:9); k.x(1) = k.x(1) + k.vd; k.vd = .98*k.vd; tron = @(x) sign(x)*floor(abs(x)+.5); if abs(ut - k.h) > k.chet, k.h = tron(ut); end
q = .7656*k.h + k.hp(1); k.hp = [-2*.7656*k.h + 1.47548044*q + k.hp(2), .7656*k.h - .58691951*q]; k.nl = k.nl + .0198*(q^2 - k.nl); ngat = false;      % canh: xung bu dao dong tren 60 Hz lien 60 ms thi rut ve 0
if k.nl <= k.nguong^2, k.dem = 0; elseif k.dem < 60, k.dem = k.dem + 1; else, ngat = true; end
if j == 1                                                % canh lac khop 1 quanh 4,4 Hz lien 0,3 s
    q = .01363282*k.h + k.lz(1); k.lz = [1.97198052*q + k.lz(2), -.01363282*k.h - .97273435*q]; k.lac = k.lac + .00333333*(q^2 - k.lac); if k.lac <= 9, k.dem_lac = 0; elseif k.dem_lac < 300, k.dem_lac = k.dem_lac + 1; else, ngat = true; end
end
if ngat && ~k.cat, k.cat = 1; k.tran = abs(k.h); k.buoc = k.tran/50; end
h = k.h; if k.cat, k.tran = max(k.tran - k.buoc, 0); h = kep(h, floor(k.tran+.5)); end; ra = vao + h;
end

function c = cs(x, so), t = 2*pi/80*x; c = [cos(t); sin(t); cos(2*t); sin(2*t); (so > 1)*[cos(4*t); sin(4*t)]]; end

function l = kalman_lech(rd, ra)                         % he so Kalman xac lap cua mo hinh van toc deu, lap Riccati toi dung yen
T = 1e-3; A = [1 T; 0 1]; g = [T^2/2; T]; Q = g*g.'*ra^2; P = Q + rd^2*eye(2); for i = 1:4000, k = P(:,1)/(P(1,1) + rd^2); P = A*(P - k*P(1,:))*A.' + Q; end; l = P(:,1)/(P(1,1) + rd^2);
end

function [s, hold_] = cap_nhat(s, e, xr, v, a, X)
s.k = s.k + 1; k = s.k; DQ = s.dq; qr = xr.*DQ; i0 = mod(k,64)+1; s.qr(i0,:) = qr; s.xm(i0,:) = s.xh(1:6).'; s.X(i0,:) = X; ug4 = 0;
vr = v.*DQ; s.tau = -((s.M0*(a.*DQ).').' + s.b.*vr + (s.G0*qr.').' + s.fc.*tanh(vr/.02));
tre = zeros(1,6); for j = 1:6, if k > s.dref(j), tre(j) = s.qr(mod(k-s.dref(j),64)+1,j); end; if k > s.dm(j), tre(j) = tre(j) + s.xm(mod(k-s.dm(j),64)+1,j); end; end
r = e.*DQ + qr - tre;                                    % phan du: encoder tru duong lenh va mo hinh, da canh tre
[s.g4, ug4, sach] = gon4(s.g4, r(4)/DQ(4), s.X(:,4), k); r(4) = r(4) - sach*DQ(4);
% ma sat dao chieu da biet va da bu: tru ra truoc khi loc
if k > 1, dx = X - s.X(mod(k-1,64)+1,:); else, dx = zeros(1,6); end
c = sign(dx); i = c ~= 0; h = max(0, sqrt(max(0,1 - c.*s.msz)) - abs(dx)./(2*s.ms_xs)); s.msz(i) = c(i).*(1 - h(i).^2); s.msv(i0,:) = s.msz; for j = 1:6, if k > s.dref(j), r(j) = r(j) + s.ms_b(j)*s.msv(mod(k-s.dref(j),64)+1,j)*DQ(j); end; end
s.cham = s.cham + s.loc*(r - s.cham); r = r - s.cham;
s.cl = s.cl + 3.699734660e-02*(r - s.cl); b = (r - s.cl)./DQ; s.cn = s.cn + .0125*(b.^2 - s.cn); if any(~(s.cn <= [12 15 20 12 10 1e6].^2)), s.tat = 1; end       % canh dao dong: encoder lac bat thuong thi tat phan phan hoi
d = s.xe(1:6).' + 1e-3*s.xe(7:12).'; z = r - d; s.xe(1:6) = (d + s.kl(1)*z).'; s.xe(7:12) = s.xe(7:12) + s.kl(2)*z.';      % Kalman [d, v]
if s.tat && s.w > 0, s.w = max(0, s.w - .02); end
ud = -s.w*s.G.*(s.xe(1:6) + .003*s.xe(7:12)).'./DQ;
ud(6) = 0; s.u = s.u + min(max(ud - s.u, -s.rate), s.rate); s.u = min(max(s.u, -s.umax), s.umax); tg = s.u; tg(4) = tg(4) + ug4; tg = min(max(tg, -s.umax), s.umax); i = abs(tg - s.hold) > s.hyst; s.hold(i) = round(tg(i)); hold_ = s.hold;
[s.m1, hold_(1)] = gon1(s.m1, s.u(1), e(1), X(1), k, s.umax(1), s.hyst); [s.g5, hold_(5)] = gon5(s.g5, s.u(5), e(5), s.X(:,5), k, s.umax(5), s.hyst);
if s.bo                                                  % khop 1..5: tru phan ma sat dao chieu duong lenh da bu san, khong thi bu hai lan
    for j = 1:6, m = s.ms_b(j)*s.msv(mod(k-s.dref(j),64)+1,j)*(j < 6); [s.pl(j), hold_(j)] = phan_lech(s.pl(j), s.hs, j, hold_(j), s.inj(j), e(j) + sign(m)*floor(abs(m)+.5), X(j)); if s.pl(j).cat, s.cat = 1; end; end
end
end

function s = du_doan(s, inj)
s.inj = inj; k = s.k; u = inj; s.g4.uap = inj(4) - s.u(4); u(4) = s.u(4); i0 = mod(k,64)+1; s.m1.w(mod(k-1,64)+1) = s.X(i0,1) + inj(1); s.g5.u(i0) = inj(5) - s.g5.nen; u(1) = s.u(1); u(5) = s.u(5); ua = (u.*s.dq).';
q = s.xh(1:6); s.xh = [s.AA*s.xh(1:30) + s.BA*ua + s.EA*s.tau.'; ua; q];
end

function [g, u, sach] = gon4(g, d, X, k)                 % khop 4: gon lap lai theo vi tri dong co, hoc a, b tu encoder
i0 = mod(k,64)+1; g.ud(i0) = g.uap; vt = k - 3; x = 0; ut = 0; if vt > 0, x = X(mod(vt,64)+1); ut = g.ud(mod(vt,64)+1); end
d = d - ut; g.hp = g.hp + 3.136663015e-03*(d - g.hp); d = d - g.hp; t = 2*pi*mod(x,80)/80; c = [cos(t) cos(2*t)]; n = [sin(t) sin(2*t)]; e = d - sum(g.a.*c + g.b.*n); x31 = 0; if k > 31, x31 = X(mod(k-31,64)+1); end; v = abs(X(i0) - x31)/31;
if k-1 >= 32 && v > .06 && v < 3, g.a = min(max(g.a + .004*e*c, -6), 6); g.b = min(max(g.b + .004*e*n, -6), 6); end
t = 2*pi*mod(X(i0),80)/80; u = -sum(g.a.*[cos(t) cos(2*t)] + g.b.*[sin(t) sin(2*t)]); sach = ut - u;
end

function [le, v, g] = phan_le(le, v, g, dx)              % doan phan le duoi 1 xung cua duong lenh
le = le + v + .5*g - dx; v = v + g; e = 0; av = abs(v);
if dx ~= 0, e = -le; if av < 1 && abs(dx) == 1, e = e + sign(dx)*(.5*av - .5); end; elseif le > .5, e = .5 - le; elseif le < -.5, e = -.5 - le; end
if e ~= 0, t = max(av,.02); q = min(t,1); le = le + .45*e; v = v + .18*e*q; g = g + .02*e*q*q; end
le = min(max(le,-.6),.6);
end

function [h, du] = som_muon(dx, le, v, u, h, du)         % bu nho hon 1 xung: phat xung cua duong lenh som hay muon vai ms
av = abs(v); d = -1; if dx > 0 || (dx == 0 && v > 0), d = 1; end; ka = min(av,.5); y = le + u + ka*du - h; dh = 0; if y > .53, dh = 1; elseif y < -.53, dh = -1; end
if dh*d < -abs(dx), dh = 0; end; h = h + dh; du = min(max(du + u - h, -8), 8);
end

function [g, ra] = gon1(g, ulq, e, X, k, gh, hyst)       % khop 1: driver lam muot lenh bang trung binh truot 40 ms; hoc gon 40, 20, 80 xung tu encoder roi bu (m1_buoc)
k0 = k - 1; i = @(n) mod(k0-n,64) + 1; if k0 == 0, g.w(:) = X; g.x(:) = X; end; dx = X - g.x(i(1)); g.x(i(0)) = X; [g.le, g.v, g.g] = phan_le(g.le, g.v, g.g, dx); y = sum(g.w(i(1:40)) - X)/40; hs = [.9845702 -1.968902 .9693785];
c40 = @(x) [cos(2*pi*x/40); sin(2*pi*x/40)]; gh3 = @(x) [c40(x); c40(2*x); c40(x/2)];
if abs(e) < 2000
    t = gh3(rem(X,80) + e); q = [t(1:2); y + dx - g.y0; t(3:6); e - y]; o = hs(1)*q + g.hp(:,1); g.hp(:,1) = -2*hs(1)*q - hs(2)*o + g.hp(:,2); g.hp(:,2) = hs(1)*q - hs(3)*o; q = o;
    if k0 > 300 && abs(q(8)) < 20
        g.R = .99998*g.R + q(1:7)*q(1:7).'; g.r = .99998*g.r + q(1:7)*q(8); if mod(k0,4) == 0, z = (g.R + diag([1.44 1.44 .0056 4 4 4 4]))\g.r; tr = [1.4 1.4 5 .6 .6 .3 .3].'; g.t = min(max(g.t + min(max(z - g.t,-.012),.012),-tr),tr); end
    end
end
g.y0 = y; av = abs(g.v); t = gh3(rem(X,80) + g.le + 1600/24*min(max(g.g,-.05),.05)); u = -([t(1) t(2)]*g.t(1:2)*nghich(av*25) + [t(3) t(4)]*g.t(4:5)*nghich(av*50) + [t(5) t(6)]*g.t(6:7)*nghich(av*12.5)); u = min(max(u,-6),6);
if abs(ulq - g.nen) > hyst, g.nen = round(ulq); end; if av < .02, g.h = 0; g.du = 0; else, [g.h, g.du] = som_muon(dx, g.le, g.v, u, g.h, g.du); end; ra = min(max(g.nen + g.h, -floor(gh)), floor(gh));
end

function m = nghich(f)                                   % 1/H cua trung binh truot 40 ms o f (Hz), giam ve 0 tu 18 toi 23 Hz
m = max(min((23-f)/5,1),0); p = pi*f*.04; if p >= .01, m = m*p/sin(p); end
end

function [g, ra] = gon5(g, ulq, e, X, k, gh, hyst)       % khop 5: gon 40 va 20 xung
k0 = k - 1; x = X(mod(k,64)+1); if k0 == 0, dx = 0; else, dx = x - X(mod(k-1,64)+1); end; [g.le, g.v, g.g] = phan_le(g.le, g.v, g.g, dx); hs = [.9845702 -1.968902 .9693785]; vb = (x - X(mod(max(k-4,1),64)+1))/4; ut = 0; if k > 2, ut = g.u(mod(k-2,64)+1); end; f = 2*pi*X(mod(max(k-2,1),64)+1)/40; c = cos(f); n = sin(f);
q = [c; n; c*c-n*n; 2*c*n; vb; e - ut]; o = hs(1)*q + g.hp(:,1); g.hp(:,1) = -2*hs(1)*q - hs(2)*o + g.hp(:,2); g.hp(:,2) = hs(1)*q - hs(3)*o; q = o;
if k0 > 300 && abs(vb) < 3 && abs(q(6)) < 20
    g.R = .9999*g.R + q(1:5)*q(1:5).'; g.r = .9999*g.r + q(1:5)*q(6); if mod(k0,4) == 0, z = (g.R + diag([1 1 1 1 .02]))\g.r; g.t = min(max(g.t + min(max(z(1:4).' - g.t,-.006),.006),-.6),.6); end
end
av = abs(g.v); m = min(max((av-.07)/.04,0),1); if av > 1.1, m = max((1.3-av)/.2,0); end; f = 2*pi*(x + g.le)/40; u = -m*sum(g.t.*[cos(f) sin(f) cos(2*f) sin(2*f)]); if abs(ulq - g.nen) > hyst, g.nen = round(ulq); end
if m <= 0, g.h = 0; g.du = 0; else, [g.h, g.du] = som_muon(dx, g.le, g.v, u, g.h, g.du); end; ra = min(max(g.nen + g.h, -floor(gh)), floor(gh));
end
