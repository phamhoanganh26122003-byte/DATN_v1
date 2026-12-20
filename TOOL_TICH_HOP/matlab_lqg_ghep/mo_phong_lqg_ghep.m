function kq = mo_phong_lqg_ghep(c, th, lqg, hs, che_do, tau_kieu)
%MO_PHONG_LQG_GHEP  Mo phong 1 chu: che_do = 'KHONG' hoac 'LQG_GHEP'.
%   Ban MATLAB dong-mot-mot cua mo_phong_3_che_do (Python, anh B) + LQGGhep (tich_hop/lqg/lqg_ghep.py).
%   Da kiem ban Python tuong duong: sai khac goc khau 2e-16 rad so voi mo phong goc cua tool.
%   Do: CHI 6 encoder dong co (luong tu DS). Mo-men tham chieu tau chi vao bo uoc luong Kalman.
%   tau_kieu = 'firmware' (M0, G0 tai tu the thiet ke - nhu se chay tren STM32) hoac 'nha_may'.
if nargin < 6, tau_kieu = 'firmware'; end
ts = hs.TS; q = c.q; t = c.t(:);
N  = floor((t(end) - t(1)) / ts + 1e-7);
grid = t(1) + (0:N)' * ts;
qr = interp1(t, q, min(grid, t(end)), 'linear');   % kep nhu numpy.interp
[~, vr] = gradient(qr, 1, ts);
[~, ar] = gradient(vr, 1, ts);
nf = numel(grid); nd = hs.N_DWELL;
grid = [grid; grid(end) + (1:nd)' * ts];
qr = [qr; repmat(qr(end, :), nd, 1)];
vr = [vr; zeros(nd, 6)];
ar = [ar; zeros(nd, 6)];
pd = [true(nf, 1); false(nd, 1)];
n  = numel(grid);
rel = qr - qr(1, :);
BL = hs.BL(:)'; FC = hs.FC(:)';
F = -(ar * th.M' + vr .* BL + rel * th.G' + FC .* tanh(vr / 0.02));
if strcmp(tau_kieu, 'nha_may')
    TAU = F;
else
    TAU = -(ar * lqg.M0' + vr .* BL + rel * lqg.G0' + FC .* tanh(vr / 0.02));
end
A = th.A; Bn = th.Bn; Bo = th.Bo; E = th.E;
ds = hs.DS(:)'; dq = hs.DQ_STEP(:)'; ph = hs.PHASE(:)';
CAP = hs.CAP(:)'; TRIP = hs.ERR_TRIP(:)'; TOT = hs.TOTAL_MAX(:)';
lim = hs.RATE(:)' * ts; umax = hs.UMAX(:)'; hy = hs.HYST;
Aa24 = lqg.Aa(1:24, :); Ba24 = lqg.Ba(1:24, :); Ea24 = lqg.Ea(1:24, :); K = lqg.K; L = lqg.L;
x = zeros(24, 1); up = zeros(6, 1); c0 = floor(ph);
inj = zeros(1, 6); tripped = false;
xh = zeros(30, 1); u = zeros(1, 6); hold = zeros(1, 6); cinj = zeros(1, 6);
load_ = zeros(n, 6); enc = zeros(n, 6); hold_log = zeros(n, 6); so_ngat = 0;
dung_lqg = strcmp(che_do, 'LQG_GHEP');
for k = 1:n
    counts = floor((rel(k, :) + x(1:6)') ./ ds + ph);
    yq = (counts - c0) .* ds;
    if ~dung_lqg
        ufb = zeros(1, 6);
    else
        eq = yq - rel(k, :);
        ap = ~tripped;
        % ---- LQG ghep (giong lqg_ghep_v461.c) ----
        xh = xh + L * (eq' - xh(1:6));
        v = -(K * xh)'; v(6) = 0;                 % J6 khong bu (1 buoc = 1,57 mrad)
        un = min(max(u + min(max(v - u, -lim), lim), -umax), umax); u = un;
        tg = un ./ dq; ch = abs(tg - hold) > hy;
        r = sign(tg) .* floor(abs(tg) + 0.5); hold(ch) = r(ch);
        if ap, cinj = cinj + min(max(hold - cinj, -CAP), CAP); else, cinj = zeros(1, 6); end
        ua = (cinj .* dq)';
        xh = [Aa24 * xh + Ba24 * ua + Ea24 * TAU(k, :)'; ua];
        % ---- anh B (gioi han an toan firmware, KHONG noi) ----
        e = eq ./ dq; est = sign(e) .* floor(abs(e) + 0.5);
        if any(abs(est) > TRIP) || any(abs(inj) > TOT)
            if ~tripped, so_ngat = 1; end
            tripped = true;
        end
        if (k > nf) || tripped, tgt = zeros(1, 6); else, tgt = hold; end
        inj = inj + min(max(tgt - inj, -CAP), CAP);
        ufb = inj .* dq;
    end
    load_(k, :) = qr(k, :) + x(7:12)';
    enc(k, :) = yq + qr(1, :);
    hold_log(k, :) = inj;
    xn = A * x + Bn * ufb' + Bo * up + E * F(k, :)';
    up = ufb'; x = xn;
end
P1 = fk_v461(load_, hs); P0 = fk_v461(qr, hs);
e3 = 1000 * (P1 - P0);
kq = struct('t', grid - grid(1), 'pd', pd, 'qr', qr, 'q_load', load_, 'q_enc', enc, 'e_tcp_mm', e3, ...
            'xung_bu', hold_log, 'so_lan_tu_ngat', so_ngat, 'che_do', che_do);
end
