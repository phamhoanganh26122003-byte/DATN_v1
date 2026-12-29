function r = b6_mo_phong(p, tk, qd, che_do, pt, nhieu)
% BUOC 6 - Mo phong 1 kHz. che_do: 0 KHONG, 1 LQR (khong dung encoder), 2 LQG (goc + van toc encoder).
% p, tk: tham so va bo dieu khien; qd: quy dao; pt: tham so robot "that" (co the lech p de kiem ben).
% nhieu (n x 6, Nm, khong bat buoc): mo-men la tac dung len khau ma bo dieu khien KHONG biet truoc.
if nargin < 5 || isempty(pt), pt = p; pt.kM = 1; pt.kK = 1; end
Ts = p.Ts; t = (0:Ts:qd.t(end)).'; n = numel(t);
q = interp1(qd.t, qd.q, t, 'spline'); v = zeros(n,6); a = zeros(n,6);
for j = 1:6, v(:,j) = gradient(q(:,j), Ts); a(:,j) = gradient(v(:,j), Ts); end
dqr = q - repmat(q(1,:), n, 1);
S = b3_mo_hinh_ghep(pt, pt.q_tk, pt.kM, pt.kK);         % robot that, tuyen tinh quanh tu the pt.q_tk (mac dinh = tu the thiet ke)
ii = unique([1:20:n, n]); Gq = zeros(numel(ii),6);       % trong luc THAT g(q) - g(HOME), phi tuyen, tinh moi 20 ms
for k = 1:numel(ii), [~, gk] = b2_dong_luc_hoc(p, q(ii(k),:)); Gq(k,:) = pt.kM*gk.'; end
Gq = interp1(t(ii), Gq - repmat(Gq(1,:),numel(ii),1), t, 'linear');
fr = -(a*S.M.' + v.*repmat(p.b,n,1) + Gq + repmat(p.fc,n,1).*tanh(v/0.02));      % luc tham chieu len khau
if nargin > 5, fr = fr + nhieu; end
s = tk.s;
ft = -(a*s.M.' + v.*repmat(p.b,n,1) + dqr*p.G_tt.' + p.he_so_ma_sat*repmat(p.fc,n,1).*tanh(v/0.02));   % tau: bo dieu khien biet
dm = max(0, round(pt.tre_ms - 2e3*pt.zz./pt.wn)); dr = round(pt.tre_ms);
x = zeros(24,1); xm = zeros(36,1); xe = zeros(36,1); up = zeros(6,1); u = zeros(6,1); hold_ = zeros(6,1); inj = zeros(6,1);
cham = zeros(6,1); rt = zeros(6,1); lam = 1 - exp(-2*pi*p.loc_cham_hz*Ts);
XL = zeros(n,6); XM = zeros(n,6); XMh = zeros(n,6); ENC = zeros(n,6); U = zeros(n,6); dq = p.dq.';
for k = 1:n
    XM(k,:) = x(1:6).'; XL(k,:) = x(7:12).'; XMh(k,:) = xm(1:6).'; y = zeros(6,1); r0 = zeros(6,1);
    for j = 1:6                                          % encoder: tre + luong tu 1 dem
        y(j) = floor((dqr(max(k-dr(j),1),j) + (k>dm(j))*XM(max(k-dm(j),1),j))/dq(j) + 0.37)*dq(j);
        r0(j) = y(j) - dqr(max(k-tk.d_ref(j),1),j) - (k>tk.d_m(j))*XMh(max(k-tk.d_m(j),1),j);
    end
    ENC(k,:) = y.';
    if che_do > 0
        if che_do == 2
            cham = cham + lam*(r0 - cham); rr = r0 - cham;        % bo phan troi cham < 1 Hz
            z = [rr; (rr - rt)/Ts]; rt = rr;                      % goc + van toc
            xe = xe + tk.L*(z - s.C*xe);
        end
        ud = -tk.K*xm - tk.K2*xe + tk.KT*ft(k,:).';
        lim = p.u_toc_do.'.*dq; um = p.u_max.'.*dq;
        u = u + min(max(ud - u, -lim), lim); u = min(max(u, -um), um);
        moi = abs(u./dq - hold_) > p.hyst; hold_(moi) = round(u(moi)./dq(moi));
        inj = inj + min(max(hold_ - inj, -p.u_toc_do.'), p.u_toc_do.');   % xung bu THUC PHAT
        ua = inj.*dq;
        xm = s.Aa*xm + s.Ba*ua + s.Ea*ft(k,:).';  xe = s.Aa*xe;
    else
        ua = zeros(6,1);
    end
    U(k,:) = inj.';
    x = S.A*x + S.Bn*ua + S.Bo*up + S.E*fr(k,:).'; up = ua;
end
e = zeros(n,3);                                          % sai lech dau but (mm)
for k = 1:n
    T1 = b2_dong_hoc(p, q(k,:) + XL(k,:)); T0 = b2_dong_hoc(p, q(k,:)); e(k,:) = 1000*(T1(1:3,4,7) - T0(1:3,4,7)).';
end
r.t = t; r.e_mm = e; r.rung_mm = loc_cao(e, 5, Ts); r.u_buoc = U; r.enc_lech_buoc = (ENC - dqr)./repmat(p.dq,n,1); r.q_khau = XL;
but = interp1(qd.t, double(qd.but), t, 'nearest') > 0.5; r.but = but;
r.dqr = dqr; r.v = v; r.a = a; r.enc = ENC;                % dau vao cua bo dieu khien, dung o b10
r.rung_rms = sqrt(mean(sum(r.rung_mm(but,:).^2, 2)));
end
function y = loc_cao(x, fc, Ts)
% Loc thong cao 5 Hz khong lech pha (bac 2, chay xuoi + nguoc) - khong can Signal Toolbox
w = tan(pi*fc*Ts); c = 1/(1 + sqrt(2)*w + w^2); b = c*[1 -2 1]; a = [1 2*c*(w^2-1) c*(1 - sqrt(2)*w + w^2)];
y = flipud(filter(b, a, flipud(filter(b, a, x))));
end
