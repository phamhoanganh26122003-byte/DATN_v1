function dw_m = servo_actuator_motor_loss(q_drv_cmd_rel, dq_ref, ddq_ref, w_m, q_m_rel, tau_s_out, tau_dist_m, jm, driver_wn, driver_wn_scale, driver_zeta, G_init, delta_eq_0, tc_m, eta_g, st_ratio, w_s, w_eps, loss_enable)
%#codegen
% Servo driver + dong co CO HAO HUT - Claude 2026-12-12 (dot D3). Giu cong vao/ra cua servo_actuator_motor cu.
% Them ma sat phia dong co (quy ve khau, N.m):
%   F = [Tc + (1-eta)*|tau_s|]*tanh(w/w_eps) + (st_ratio-1)*Tc*exp(-(w/w_s)^2)*tanh(w/w_eps)
%   Tc: Coulomb (khoi dong) hop so + o bi; (1-eta)|tau_s|: ton hao ti le tai (hieu suat eta); Stribeck khi gan dung yen.
% loss_enable = 0 -> trung khoi cu.
dw_m = zeros(6, 1);
q_drv_cmd_rel = q_drv_cmd_rel(:); dq_ref = dq_ref(:); ddq_ref = ddq_ref(:);
w_m = w_m(:); q_m_rel = q_m_rel(:); tau_s_out = tau_s_out(:); tau_dist_m = tau_dist_m(:);
for j = 1:6
    wn = driver_wn(j) * driver_wn_scale; zt = driver_zeta(j);
    Fm = 0.0;
    if loss_enable > 0.5
        sg = tanh(w_m(j) / w_eps);
        fc = tc_m(j) + (1.0 - eta_g(j)) * abs(tau_s_out(j));
        Fm = fc * sg + (st_ratio - 1.0) * tc_m(j) * exp(-(w_m(j) / w_s)^2) * sg;
    end
    dw_m(j) = wn*wn*(q_drv_cmd_rel(j) + delta_eq_0(j) - q_m_rel(j)) + 2.0*zt*wn*(dq_ref(j) - w_m(j)) + ddq_ref(j) ...
              - (tau_s_out(j) - G_init(j) - tau_dist_m(j) + Fm) / jm(j);
end
end
