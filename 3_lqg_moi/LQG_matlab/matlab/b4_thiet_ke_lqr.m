function [K, rho, KT] = b4_thiet_ke_lqr(p, s)
% BUOC 4 - LQR: J = tong( q_load*|q_khau|^2 + q_motor*|q_dc|^2 + rw*|u|^2 ),  u = -K x + KT*tau
% KT: bu truc tiep mo-men quy dao tau. Can bang x = A x + B u + E tau voi q_khau = 0 -> x = X tau, u = N tau -> KT = he_so_tau.*(N + K X)
Q = zeros(36); Q(1:6,1:6) = p.q_motor*eye(6); Q(7:12,7:12) = p.q_load*eye(6); R = diag(p.rw);
P = giai_dare(s.Aa, s.Ba, Q, R);
K = (R + s.Ba.'*P*s.Ba)\(s.Ba.'*P*s.Aa);
rho = max(abs(eig(s.Aa - s.Ba*diag(double(p.u_max > 0))*K)));      % phai < 1; khop co u_max = 0 (K6) khong bu nen khong tinh
C = zeros(6,36); C(:,7:12) = eye(6);
XN = [eye(36)-s.Aa, -s.Ba; C, zeros(6)]\[s.Ea; zeros(6)];
KT = diag(p.he_so_tau)*(XN(37:42,:) + K*XN(1:36,:));
end
