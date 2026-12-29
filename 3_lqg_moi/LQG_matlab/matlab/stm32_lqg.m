function [s, hold_] = stm32_lqg(varargin)
% Luat dieu khien STM32, 1 ms/lan, CHI doc encoder. Chuyen tung dong tu 4_stm32/firmware_stm32_khu_gon/Core: Src/lqg_rung_khau_v461.c, Inc/lqg_phan_lech_v461.h (so thuc 64 bit thay vi 32 bit).
% Bo LQG nhu LQG_PHAN_LECH_BAT trong lenh17_config.h: p.bo_lqg = 1 (mac dinh, C105): Kalman + LQR rieng o khop 2 va 4, khu gon khop 1, 5, khop 3 khong bu. p.bo_lqg = 0 (C104): Kalman khop 2, khu gon khop 1, 4, 5.
% K, L cua C105 doc thang tu Inc/lqg_phan_lech_he_so.h, nen doi he so bang tool thi MATLAB doi theo.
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
s.g1 = struct('A',so.G1_A,'B',so.G1_B,'z',zeros(16,4,3),'hp',zeros(16,4,2),'R',zeros(16,6),'r',zeros(16,3),'yy',zeros(16,1),'J',zeros(16,1),'a',0,'b',0,'a2',0,'b2',0,'le',0,'v',0,'g',0,'du',0,'R5',zeros(5),'r5',zeros(5,1),'hp5',zeros(2),'w',zeros(64,1),'nen',0,'h',0,'mh',16);
s.g5 = struct('hp',zeros(6,2),'R',zeros(5),'r',zeros(5,1),'t',zeros(1,4),'le',0,'v',0,'g',0,'du',0,'u',zeros(64,1),'h',0,'nen',0);
s.inj = z6; s.bo = 1; if isfield(p,'bo_lqg'), s.bo = p.bo_lqg; end
if s.bo, [s.AN, s.pl] = doc_he_so(); for j = 1:6, s.pl(j).x = zeros(7,1); s.pl(j).u = zeros(8,1); s.pl(j).uo = zeros(8,1); s.pl(j).cu = zeros(8,1); s.pl(j).P = diag([1 4 4 4 4 .1 .1]); s.pl(j).nl = 0; s.pl(j).hp = [0 0]; s.pl(j).tran = 0; s.pl(j).buoc = 0; s.pl(j).h = 0; s.pl(j).vao = 0; s.pl(j).dem = 0; s.pl(j).dau = 0; s.pl(j).cat = 0; end; end
end

function [AN, c] = doc_he_so()                           % he so C105: doc file .h cua firmware; khong thay thi dung ban chep duoi day (29/12/2026)
AN = [0.79896966 0.75512323 -0.36071395 0.48582744]; H = zeros(6,26); H([1 5 6],3) = 1;
H(2,:) = [1 0 0 2 2 .8 0 .52044893 .22856947 .1809247 .09 0 .09 .083333333 .16681236 .16707223 0 0 0 0 0 0 0 2 60 1.5];
H(4,:) = [1 1 0 2 1 .4 .6 .12661576 .036048187 .0039195654 .0025 1.6e-5 .0025 .13020833 .055899229 .056114214 0 0 0 0 0 0 0 2 20 3];
d = fileparts(mfilename('fullpath')); so = @(x) sscanf(regexprep(regexprep(x,'(?<=[\d.])[uf]',''),'[{},\s]+',' '),'%f').';
for i = 1:4
    d = fileparts(d); f = fullfile(d,'4_stm32','firmware_stm32_khu_gon','Core','Inc','lqg_phan_lech_he_so.h'); if exist(f,'file') ~= 2, continue; end
    x = regexprep(fileread(f),'/\*.*?\*/',''); a = regexp(x,'LQGL_AN\[4\]\s*=\s*\{([^}]*)\}','tokens','once'); AN = so(a{1}); a = regexp(x,'LQGL_HS\[6\]\s*=\s*\{(.*?)\};','tokens','once'); v = so(a{1}); assert(numel(v) == 156, 'Khong doc duoc %s', f); H = reshape(v,26,6).'; break
end
c = struct('bat',num2cell(H(:,1).'),'gon',num2cell(H(:,2).'),'giu',num2cell(H(:,3).'),'tre',num2cell(H(:,4).'),'dc',num2cell(H(:,5).'),'le',num2cell(H(:,6).'),'dl',num2cell(H(:,7).'),'kf',[],'w2',[],'vv',num2cell(H(:,14).'),'kd',num2cell(H(:,15).'),'ku',[],'v_max',num2cell(H(:,24).'),'u_max',num2cell(H(:,25).'),'nguong',num2cell(H(:,26).'));
for j = 1:6, c(j).kf = H(j,8:10); c(j).w2 = H(j,11:13); c(j).ku = H(j,16:23); end
end

function [k, ra] = phan_lech(k, AN, vao, yc, e, X)       % LQG phan lech, mot khop, 1 ms (lqg_phan_lech_v461.h). y = d + gon + n (rung rieng 110 Hz) + u(k-T); u = u_d - gon
kep = @(x,g) min(max(x,-g),g); if ~k.giu, vao = 0; end; if ~k.bat, ra = vao; return; end
e = kep(e,20000); if ~k.dau, k.dau = 1; k.x(1) = e; k.vao = vao; k.cu(:) = X; ra = vao; return; end
k.cu = [X; k.cu(1:7)]; y = e + (X - k.cu(k.dc+1))*(1-k.dl) + (X - k.cu(k.dc+2))*k.dl; v = .25*(X - k.cu(5)); av = abs(v); k.u = [yc - k.vao; k.u(1:7)]; k.vao = vao; uT = k.u(k.tre)*(1-k.le) + k.u(k.tre+1)*k.le;
if k.gon                                                 % Kalman co gon 80 xung: C doi theo vi tri truc nen tinh lai do loi moi nhip
    t = 2*pi/80*(rem(X,80) + e); C = [1; cos(t); sin(t); cos(2*t); sin(2*t); 1; 0]; if ~(av > .03 && av < 3.2), m = [1 0 0 0 0 1 1].'; else, m = ones(7,1); end
    Pc = k.P*(m.*C); S = k.vv + sum(m.*C.*Pc); k.x = k.x + Pc/S*(y - uT - C.'*k.x); P = k.P - Pc*Pc.'/S; A = eye(7); A(6:7,6:7) = reshape(AN,2,2).'; P = A*P*A.'; P(7,7) = P(7,7) + k.w2(3); P(1,1) = P(1,1) + k.w2(1); for i = 2:5, P(i,i) = min(P(i,i) + k.w2(2), 4); end; k.P = (P + P.')/2;
else, nu = y - uT - k.x(1) - k.x(6); k.x([1 6 7]) = k.x([1 6 7]) + k.kf.'*nu; end
du = -k.kd*k.x(1) - k.ku(1:k.tre+1)*k.uo(1:k.tre+1); ud = kep(k.uo(1) + kep(du,k.v_max), k.u_max); k.uo = [ud; k.uo(1:7)]; ut = ud;
if k.gon, m = min(max((3.2-av)*1.6,0),1); t = 2*pi/80*(rem(X,80) + .8*v); ut = ut - m*kep([cos(t) sin(t) cos(2*t) sin(2*t)]*k.x(2:5), 8); end
k.x(6:7) = reshape(AN,2,2).'*k.x(6:7); tron = @(x) sign(x)*floor(abs(x)+.5); if abs(ut - k.h) > .6, k.h = tron(ut); end
o = .7656*k.h + k.hp(1); k.hp = [-2*.7656*k.h + 1.47548044*o + k.hp(2), .7656*k.h - .58691951*o]; k.nl = k.nl + .0198*(o^2 - k.nl);      % canh: xung bu dao dong tren 60 Hz lien 60 ms thi rut ve 0
if k.nl <= k.nguong^2, k.dem = 0; elseif k.dem < 60, k.dem = k.dem + 1; elseif ~k.cat, k.cat = 1; k.tran = abs(k.h); k.buoc = k.tran/50; end
h = k.h; if k.cat, k.tran = max(k.tran - k.buoc, 0); h = kep(h, floor(k.tran+.5)); end; ra = vao + h;
end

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
[s.g1, hold_(1)] = gon1(s.g1, s.u(1), e(1), s.X(:,1), k, s.umax(1), s.hyst); [s.g5, hold_(5)] = gon5(s.g5, s.u(5), e(5), s.X(:,5), k, s.umax(5), s.hyst);
if s.bo                                                  % C105. Khop 2: tru phan ma sat dao chieu duong lenh da bu san, khong thi bu hai lan
    sua = zeros(1,6); m = s.ms_b(2)*s.msv(mod(k-s.dref(2),64)+1,2); sua(2) = -sign(m)*floor(abs(m)+.5); for j = 1:6, [s.pl(j), hold_(j)] = phan_lech(s.pl(j), s.AN, hold_(j), s.inj(j), e(j) - sua(j), X(j)); if s.pl(j).cat, s.tat = 1; end; end
end
end

function s = du_doan(s, inj)
s.inj = inj; k = s.k; u = inj; s.g4.uap = inj(4) - s.u(4); u(4) = s.u(4); i0 = mod(k,64)+1; s.g1.w(i0) = s.X(i0,1) + inj(1); s.g5.u(i0) = inj(5) - s.g5.nen; u(1) = s.u(1); u(5) = s.u(5); ua = (u.*s.dq).';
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

function [g, ra] = gon1(g, ulq, e, X, k, gh, hyst)       % khop 1: 16 mo hinh driver chay song song, chon mo hinh khop encoder nhat, bu gon 40 va 20 xung
k0 = k - 1; if k0 == 0, dx = 0; else, dx = X(mod(k,64)+1) - X(mod(k-1,64)+1); end; [g.le, g.v, g.g] = phan_le(g.le, g.v, g.g, dx); x = X(mod(k,64)+1); hs = [.9845702 -1.968902 .9693785]; t40 = 2*pi/40;
if abs(e) < 2000
    ct = cos(t40*x); sn = sin(t40*x); cd = cos(t40*(x+e)); sd = sin(t40*(x+e)); w1 = [repmat(lay(g.w,k0-16,X),15,1); lay(g.w,k0-1,X)]; w2 = [repmat(lay(g.w,k0-17,X),15,1); lay(g.w,k0-2,X)]; dw = w1 - w2; vt = g.z(:,1,1); U = [0 ct sn]; l0 = [ones(15,1); 0];
    for m = 1:3
        z = g.z(:,:,m); q = g.B*U(m); for c = 1:4, q = q + g.A(:,:,c).*z(:,c); end
        if m == 1, q = q + g.B.*dw.*[ones(16,1) l0 ones(16,2)] - dw.*[ones(16,1) ones(16,1) zeros(16,2)]; else, q(16,:) = 0; end; g.z(:,:,m) = q;
    end
    y = g.z(:,1,1); s = [x - w1 + e - y + 3*g.v*l0, g.z(:,1,2), g.z(:,1,3), y - vt + dw]; s(16,2) = cd; s(16,3) = sd; o = hs(1)*s + g.hp(:,:,1); g.hp(:,:,1) = -2*hs(1)*s - hs(2)*o + g.hp(:,:,2); g.hp(:,:,2) = hs(1)*s - hs(3)*o; s = o;
    x5 = [cd*cd-sd*sd; 2*cd*sd]; o = hs(1)*x5 + g.hp5(:,1); g.hp5(:,1) = -2*hs(1)*x5 - hs(2)*o + g.hp5(:,2); g.hp5(:,2) = hs(1)*x5 - hs(3)*o; q5 = [s(16,2:4).'; o];
    if k0 >= 300
        g.R5 = .99998*g.R5 + q5*q5.'; g.r5 = .99998*g.r5 + q5*s(16,1); g.R = .99998*g.R + [s(:,2).^2 s(:,2).*s(:,3) s(:,3).^2 s(:,2).*s(:,4) s(:,3).*s(:,4) s(:,4).^2]; g.r = .99998*g.r + s(:,2:4).*s(:,1); g.yy = .99998*g.yy + s(:,1).^2;
    end
end
i = mod(k0,16) + 1; [~, g.J(i)] = giai3(g, i);
if mod(k0,64) == 63, [Jm, m] = min(g.J(1:15)); ti = g.J(16)/(Jm + 1); if (g.mh == 16 && ti < 1) || (g.mh ~= 16 && ti < .95), m = 16; end; if (m == 16) ~= (g.mh == 16) || g.J(m) < .98*g.J(g.mh) - .5, g.mh = m; end; end
loai = g.mh == 16; if loai, t = (g.R5 + diag([1.44 1.44 .0056 4 4]))\g.r5; t2 = t(4:5); else, t = giai3(g, g.mh); t2 = [0; 0]; end
kep = @(d,m) min(max(d,-m),m); g.a2 = kep(g.a2 + kep(t2(1)-g.a2,.001),.4); g.b2 = kep(g.b2 + kep(t2(2)-g.b2,.001),.4); g.a = g.a + kep(t(1)-g.a,.002); g.b = g.b + kep(t(2)-g.b,.002); bd = hypot(g.a,g.b); if bd > .8, g.a = g.a*.8/bd; g.b = g.b*.8/bd; end
av = abs(g.v); kd = 1; px = 0; T = 15; dau = 1; if g.v < 0, dau = -1; end
if loai, T = 0; w = t40*av*12.5; h = 1 - w*w; kd = min(sqrt(h*h + 2.25*w*w),5); px = dau*(atan2(1.5*w,h) - 1.5*w)/t40; end
f = t40*(x + g.le + T*(g.v + .5*T*g.g) + px); m = min(max((av-.1)/.06,0),1); if av > 1.6, m = 0; end; u2 = 0; m2 = 0;
if loai, w = 2*t40*av*12.5; h = 1 - w*w; k2 = min(sqrt(h*h + 2.25*w*w),5); px2 = dau*(atan2(1.5*w,h) - 1.5*w)/(2*t40); m2 = min((av-.05)/.03,1); if av > .45, m2 = (.55-av)/.1; end; m2 = max(m2,0); f2 = 2*t40*(x + g.le + px2); u2 = -m2*k2*(g.a2*cos(f2) + g.b2*sin(f2)); end
u = -m*kd*(g.a*cos(f) + g.b*sin(f)) + u2; if abs(ulq - g.nen) > hyst, g.nen = round(ulq); end; if m <= 0 && m2 <= 0, g.h = 0; g.du = 0; else, [g.h, g.du] = som_muon(dx, g.le, g.v, u, g.h, g.du); end; ra = kep(g.nen + g.h, floor(gh));
end

function w = lay(W, k0, X), if k0 < 0, w = X(2); else, w = W(mod(k0+1,64)+1); end; end

function [t, J] = giai3(g, i)
R = g.R(i,:); r = g.r(i,:).'; A = [R(1)+1.44 R(2) R(4); R(2) R(3)+1.44 R(5); R(4) R(5) R(6)+.0056]; t = A\r; J = g.yy(i) - r.'*t;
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
