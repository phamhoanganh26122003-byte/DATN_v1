function s = b3_mo_hinh_ghep(p, q, kM, kK)
% BUOC 3 - Mo hinh ghep 6 khop, roi rac 1 ms.
% x(24) = [q_dc; q_khau; w_dc; w_khau] (lech so voi tham chieu); them u_tre(6), q_dc_truoc(6) -> 36 trang thai.
% kM, kK: he so nhan khoi luong / do cung (mac dinh 1) de kiem do ben.
if nargin < 3, kM = 1; end
if nargin < 4, kK = 1; end
[M, ~] = b2_dong_luc_hoc(p, q); M = M*kM; dG = zeros(6);
for j = 1:6
    e = zeros(1,6); e(j) = 1e-5; [~,G1] = b2_dong_luc_hoc(p,q+e); [~,G2] = b2_dong_luc_hoc(p,q-e);
    dG(:,j) = (G1-G2)*kM/2e-5;
end
iM = inv(M); iJ = diag(1./p.Jm); Kt = diag(p.kk*kK); Ct = diag(p.cc); W = diag(p.wn.^2); D = diag(2*p.zz.*p.wn);
Z = zeros(6); I6 = eye(6);
A = [Z Z I6 Z; Z Z Z I6; -W-iJ*Kt iJ*Kt -D-iJ*Ct iJ*Ct; iM*Kt -iM*(Kt+dG) iM*Ct -iM*(Ct+diag(p.b))];
B = [Z; Z; W; Z];  E = [Z; Z; Z; iM];
aug = zeros(36); aug(1:24,1:24) = A; aug(1:24,25:30) = B; aug(1:24,31:36) = E;
F = expm(aug*p.Ts); Fn = expm(aug*(p.Ts - p.tre_tinh_toan_s));
s.A = F(1:24,1:24); s.Bn = Fn(1:24,25:30); s.Bo = F(1:24,25:30) - Fn(1:24,25:30); s.E = F(1:24,31:36);
s.M = M; s.dG = dG;
s.Aa = zeros(36); s.Aa(1:24,1:24) = s.A; s.Aa(1:24,25:30) = s.Bo; s.Aa(31:36,1:6) = I6;
s.Ba = [s.Bn; I6; Z];  s.Ea = [s.E; Z; Z];
% Do luong: CHI encoder dong co - goc va van toc sai phan (khong IMU)
s.C = zeros(12,36); s.C(1:6,1:6) = I6; s.C(7:12,1:6) = I6/p.Ts; s.C(7:12,31:36) = -I6/p.Ts;
end
