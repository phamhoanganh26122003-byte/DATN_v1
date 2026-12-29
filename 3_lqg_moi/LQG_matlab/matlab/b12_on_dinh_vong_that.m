function rho = b12_on_dinh_vong_that(p, tk, pt)
% BUOC 12 - On dinh cua vong LQG THAT: robot (pt, co the lech mo hinh) + tre encoder + loc troi + Kalman + K, K2; K6 khong bu.
% rho(A-BK) va rho(Kalman) o buoc 4-5 KHONG chua do tre encoder va he_so_hc, nen van < 1 ca khi vong that mat on dinh.
% Bo qua luong tu, gioi han toc do va u_max (vong tuyen tinh). rho < 1: on dinh.
if nargin < 3, pt = p; pt.kM = 1; pt.kK = 1; end
S = b3_mo_hinh_ghep(pt, pt.q_tk, pt.kM, pt.kK); s = tk.s; Ts = p.Ts;
dm = max(0, round(pt.tre_ms - 2e3*pt.zz./pt.wn)); lam = 1 - exp(-2*pi*p.loc_cham_hz*Ts);   % giong b6_mo_phong
N = max([dm tk.d_m]) + 1; bat = diag(double(p.u_max > 0));
% Trang thai: x(24) u_truoc(6) nho q_dc robot(6N) xm(36) nho q_dc mo hinh(6N) xe(36) cham(6) rt(6)
c = cumsum([0 24 6 6*N 36 6*N 36 6 6]); I = eye(c(end)); o = @(i) I(c(i)+1:c(i+1), :);
x = o(1); up = o(2); bx = o(3); xm = o(4); bm = o(5); xe = o(6); cham = o(7); rt = o(8);
bx = [x(1:6,:); bx(1:end-6,:)]; bm = [xm(1:6,:); bm(1:end-6,:)];
r0 = zeros(6, c(end)); for j = 1:6, r0(j,:) = bx(6*dm(j)+j,:) - bm(6*tk.d_m(j)+j,:); end
cham = cham + lam*(r0 - cham); rr = r0 - cham; z = [rr; (rr - rt)/Ts];
xe = xe + tk.L*(z - s.C*xe); u = -bat*(tk.K*xm + tk.K2*xe);
F = [S.A*x + S.Bn*u + S.Bo*up; u; bx; s.Aa*xm + s.Ba*u; bm; s.Aa*xe; cham; rr];
rho = max(abs(eig(F)));
end
