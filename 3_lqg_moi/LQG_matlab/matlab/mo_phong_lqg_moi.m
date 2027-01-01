function r = mo_phong_lqg_moi(p, so, L, bat)
% Robot sat log that 24/12/2026 (khop dan hoi, tre, gon dong co, ma sat dao chieu, tron xung) + luat dieu khien chay tren STM32, buoc 1 ms.
% Chuyen tu 3_lqg_moi/code/mo_phong_sat_log.py va 4_stm32/.../lqg_rung_khau_v461.c, lqg_phan_lech_v461.h. Khong co nhieu dong co do that.
% L: t (nut 20 ms), q (lenh, rad, chua tron), n, vr (bang nut da tron), qm (goc MUON toi, rad), but.
% bat: false = KHONG bu; true = LQG (duong lenh L phai da cong LQR nhin truoc; STM32 chay LQG du 6 khop + khu gon khop 1,5, ban C116; p.bo_lqg = 0: xem stm32_lqg.m)
T = L.t(end); n = round(T*1000) + 600; x = (0:n-1).'*1e-3; xc = min(x,T); trong = x < T; DQ = p.dq; off = L.n(1,:);
% Duong phat that (da thuc bac ba STM32) va duong chua tron
[P, V, A] = phat(L, x); pp = spline(L.t(:).', [zeros(1,6); L.q./DQ; zeros(1,6)].'); [br,co,~,~,d] = unmkpp(pp); d1 = mkpp(br,[3*co(:,1) 2*co(:,2) co(:,3)],d); d2 = mkpp(br,[6*co(:,1) 2*co(:,2)],d);
ple = ppval(pp,xc.').' - off; vle = ppval(d1,xc.').'.*trong; ale = ppval(d2,xc.').'.*trong; q = (ple + off).*DQ;
xm = min(max(x-.003,0),T); qmuon = pchip(L.t(:).', L.qm.', xm.').'; b = interp1(L.t, double(L.but), min(max(x-.003,L.t(1)),T)) > .5; ib = find(b); if isempty(ib), ib = (1:n).'; end; tt = qmuon(ib(floor(numel(ib)/2)+1),:);
ii = 1:20:n; Mk = zeros(numel(ii),6,6); gk = zeros(numel(ii),6); for i = 1:numel(ii), [M,G] = b2_dong_luc_hoc(p,q(ii(i),:)); Mk(i,:,:) = M; gk(i,:) = G.'; end
g = interp1(ii.', gk, (1:n).'); g(ii(end):n,:) = repmat(gk(end,:), n-ii(end)+1, 1); km = min(floor(((0:n-1).'+10)/20), numel(ii)-1) + 1; M = Mk(km,:,:); [Md,~] = b2_dong_luc_hoc(p, tt); md = Md(:,1).';
[~,~,a2] = phat(L, x+5e-4); da = (a2 - ppval(d2,min(x+5e-4,T).').'.*(x+5e-4 < T)).*DQ;
w = 80; z = .75; K = 2000; a0 = K^2 + 2*z*w*K + w^2; y = filter(w^2*[1 2 1]/a0, [1, 2*(w^2-K^2)/a0, (K^2-2*z*w*K+w^2)/a0], da(:,1)-da(1,1)) + da(1,1); y = [y(4:end); repmat(y(end),3,1)];     % driver khop 1 loc lenh 80 rad/s
qt = nhan(M, ale.*DQ) + g - g(1,:) + nhan(M(:,:,2:6), da(:,2:6)) + da(:,1).*md + (M(:,:,1) - md).*y; vr = vle.*DQ;
p2 = p; p2.wn = p.wn.*so.ND_wn; s = b3_mo_hinh_ghep(p2, tt, 1, so.ND_ks); F = -(qt + vr.*p.b + p.fc.*tanh(vr/.02))*s.E.'; Ms = [s.A s.Bn s.Bo];
nh = zeros(n,6); for j = 1:5, nh(:,j) = -so.ND_ms_b(j)*z_ma_sat(ple(:,j), so.ND_ms_xs(j)); end; nh(1:end-3,:) = nh(4:end,:);
% Vong 1 ms
st = stm32_lqg(p, b3_mo_hinh_ghep(p, p.q_tk), so); x0 = off; X = zeros(36,1); XB = zeros(n,6); ENC = XB; QL = XB; MOT = XB; UH = XB; UI = XB; inj = zeros(1,6); cap = p.u_toc_do; f0 = P(1,1); f1 = 0; tt6 = [15 0 0 0 0 16]; tlog = [0 -2.34 -1 -1.45 -2.53 0]; het = floor(T*1000) - 1; X6 = floor(P + .5); fa = floor(so.PHA); gc = so.GON(:,1:2:7); gs = so.GON(:,2:2:8); h4 = 1:4;
for k = 1:n
    MOT(k,:) = X(1:6).'; xr = X6(k,:); e = floor(P(max(k-3,1),:) + MOT(k,:)./DQ + so.PHA) - fa - xr; ENC(k,:) = e;
    if bat
        [st, h] = stm32_lqg(st, e, xr, V(k,:), A(k,:), x0 + xr); if k-1 >= het, h(:) = 0; end
        inj = inj + min(max(h - inj, -cap), cap); st = stm32_lqg(st, inj);
    end
    XB(k,:) = inj; UH(k,:) = xr - P(k,:); UI(k,:) = inj; k3 = max(k-3,1); vt = P(min(k+2,n),:) + inj; vt(6) = P(k,6) + inj(6); in = zeros(1,6);
    for j = 2:6, qk = max(k-4-tt6(j)-tlog(j),0); a = floor(qk); w = qk - a; c = ceil(qk) + 1; a = a + 1; in(j) = (1-w)*(UH(a,j) + P(a,j)) + w*(UH(c,j) + P(c,j)) + inj(j) - P(k3,j); end
    uu = xr(1) + inj(1); for i = 1:10, f1 = f1 + 1e-4*(6400*(uu-f0) - 120*f1); f0 = f0 + 1e-4*f1; end; vt(1) = f0; in(1) = f0 - P(k3,1);
    th = 2*pi*(x0 + vt).'/80*h4; X(25:30) = (in.' + sum(gc.*cos(th) + gs.*sin(th),2) + nh(k3,:).').*DQ.';
    if k > 3, QL(k-3,:) = X(7:12).'; end; if k == n, QL(n-2:n,:) = repmat(X(7:12).',3,1); end
    y = Ms*X + F(k3,:).'; X(31:36) = X(25:30); X(1:24) = y;
end
% Danh gia: rung dau but 5-40 Hz so voi duong MUON di, luc but tren giay (mm)
J = zeros(n,3,6); for j = 1:6, e = zeros(1,6); e(j) = 1e-5; J(:,:,j) = (fk(p,qmuon+e) - fk(p,qmuon-e))/2e-5*1e3; end
E = nhan(J, off.*DQ + P.*DQ + QL - qmuon); H = loc_dai(so.SOS, E); Hk = loc_dai(so.SOS, off.*DQ + P.*DQ + QL - qmuon); r = struct('t',x,'e_mm',E,'rung_mm',H,'rung_khau',Hk,'u_buoc',XB,'enc',ENC,'but',b,'q_khau',off.*DQ + P.*DQ + QL - qmuon,'q_muon',qmuon,'q_that',off.*DQ + P.*DQ + QL,'canh',0);
r.rung_rms = sqrt(mean(sum(H(b,:).^2,2))); r.lech_rms = sqrt(mean(sum(E(b,:).^2,2))); if bat, r.canh = st.tat || st.cat; end
end

function [p, v, a] = phat(L, x)                          % vi tri (xung ke tu nut dau), van toc, gia toc cua doan bac ba STM32 phat
t = L.t(:); m = numel(t); i = min(max(floor((x + 1e-9)/.02),0),m-2) + 1; h = .02; s = min(max((x - t(i))/h,0),1); Q = L.n - L.n(1,:); p0 = Q(i,:); p1 = Q(i+1,:); v0 = L.vr(i,:)/.16; v1 = L.vr(i+1,:)/.16;
p = p0.*(2*s.^3-3*s.^2+1) + h*v0.*(s.^3-2*s.^2+s) + p1.*(-2*s.^3+3*s.^2) + h*v1.*(s.^3-s.^2); v = (p0.*(6*s.^2-6*s) + p1.*(-6*s.^2+6*s))/h + v0.*(3*s.^2-4*s+1) + v1.*(3*s.^2-2*s);
a = ((p0.*(12*s-6) + p1.*(-12*s+6))/h + v0.*(6*s-4) + v1.*(6*s-2))/h; o = x >= t(end); v(o,:) = 0; a(o,:) = 0;
end

function y = nhan(M, x), y = zeros(size(M,1),size(M,2)); for j = 1:size(M,3), y = y + M(:,:,j).*x(:,j); end; end

function X = fk(p, Q)
n = size(Q,1); R = repmat(reshape(eye(3),1,3,3),n,1); X = zeros(n,3);
for j = 1:6
    c = cos(Q(:,j)); s = sin(Q(:,j)); ca = round(cos(p.alpha(j))); sa = round(sin(p.alpha(j))); a = R(:,:,1).*c + R(:,:,2).*s; y = -R(:,:,1).*s + R(:,:,2).*c; X = X + p.a(j)*a + p.d(j)*R(:,:,3); z = R(:,:,3); R = cat(3, a, y*ca + z*sa, -y*sa + z*ca);
end
end

function y = loc_dai(S, x)                               % thong dai 5-40 Hz (Butterworth bac 4), chay xuoi + nguoc, khong lech pha
d = min(1500, size(x,1)-1); y = [2*x(1,:) - x(d+1:-1:2,:); x; 2*x(end,:) - x(end-1:-1:end-d,:)]; y = y - y(1,:); for l = 1:2, for i = 1:4, y = filter(S(i,1:3), S(i,4:6), y); end; y = flipud(y); end; y = y(d+1:end-d,:);
end
