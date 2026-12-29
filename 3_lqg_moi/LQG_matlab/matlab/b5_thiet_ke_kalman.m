function [L, K2, d_ref, d_m, rho] = b5_thiet_ke_kalman(p, s, K)
% BUOC 5 - Kalman 36 trang thai, 12 phep do = goc + van toc 6 encoder.
% Phan du da canh tre: r(k) = enc(k) - q_ref(k-d_ref) - q_m(k-d_m);  K2(j,:) = he_so_hc * K(j,:) * A^d_m(j)
s2 = p.dq.^2/12;                                       % nhieu luong tu 1 dem
V = [diag(s2) diag(s2/p.Ts); diag(s2/p.Ts) diag(2*s2/p.Ts^2)];
W = p.w_luc*(s.Ea*s.Ea.') + 1e-14*eye(36);
S = giai_dare(s.Aa.', s.C.', W, V);
L = S*s.C.'/(s.C*S*s.C.' + V);
rho = max(abs(eig(s.Aa - s.Aa*L*s.C)));  % phai < 1
d_ref = round(p.tre_ms);
d_m   = max(0, round(p.tre_ms - 2e3*p.zz./p.wn));      % tru phan tre driver da co trong mo hinh
K2 = zeros(6,36);
for j = 1:6, K2(j,:) = p.he_so_hc*K(j,:)*s.Aa^d_m(j); end
end
