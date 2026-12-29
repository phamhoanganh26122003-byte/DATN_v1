function [u, u_buoc] = dieu_khien_c54(y, qref_rel, tau, che_do, K, K2, KT, L, C, Aa, Ba, Ea, dq, umax, rate, hyst, lam, Ts, dref, dm)
%#codegen
% Bo dieu khien LQR/LQG C54, 1 kHz, CHI nhan encoder y, goc dat qref_rel va mo-men biet truoc tau. Cung phep tinh voi b6_mo_phong.m va ma C STM32.
% che_do: 0 KHONG, 1 LQR, 2 LQG. u (rad) cong vao lenh vi tri, u_buoc: so xung bu.
persistent xm xe cham rt us giu inj RQ RM k
if isempty(k), xm = zeros(36,1); xe = zeros(36,1); cham = zeros(6,1); rt = zeros(6,1); us = zeros(6,1); giu = zeros(6,1); inj = zeros(6,1); RQ = zeros(6,64); RM = zeros(6,64); k = 0; end
i = mod(k,64) + 1; RQ(:,i) = qref_rel(:); RM(:,i) = xm(1:6);
if che_do > 0.5
    if che_do > 1.5
        r0 = zeros(6,1);
        for j = 1:6, r0(j) = y(j) - RQ(j, mod(k - dref(j),64)+1) - RM(j, mod(k - dm(j),64)+1); end
        cham = cham + lam*(r0 - cham); rr = r0 - cham; z = [rr; (rr - rt)/Ts]; rt = rr; xe = xe + L*(z - C*xe);
    end
    ud = -K*xm - K2*xe + KT*tau(:);
    for j = 1:6
        l = rate(j)*dq(j); us(j) = us(j) + min(max(ud(j) - us(j), -l), l); us(j) = min(max(us(j), -umax(j)*dq(j)), umax(j)*dq(j));
        if abs(us(j)/dq(j) - giu(j)) > hyst, giu(j) = round(us(j)/dq(j)); end
        inj(j) = inj(j) + min(max(giu(j) - inj(j), -rate(j)), rate(j));
    end
    ua = inj.*dq(:); xm = Aa*xm + Ba*ua + Ea*tau(:); xe = Aa*xe;
end
u_buoc = inj; u = inj.*dq(:); k = k + 1;
end
