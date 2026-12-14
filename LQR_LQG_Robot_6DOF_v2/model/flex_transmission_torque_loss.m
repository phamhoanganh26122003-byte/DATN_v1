function [tau_joint, tau_s_out] = flex_transmission_torque_loss(tau_dist, q_m_rel, w_m, q_sim, w_sim, q_sim_init_rad, k_nom, c_nom, backlash_half_rad, backlash_scale, b_load, k_plant_scale, backlash_enable, K1_t, K2_t, K3_t, T1_t, T2_t)
%#codegen
% Truyen dong dan hoi CO DO RO + DO CUNG 3 DOAN (harmonic drive) - Claude 2026-12-12 (dot D3).
% Giu nguyen cong vao/ra cua flex_transmission_torque cu. Khi K1_t = K2_t = K3_t = k_nom va T1_t rat lon,
% ket qua trung khoi cu (kiem bang loss_model.py, sai lech 0).
%   delta = q_m - q_l (phia khau); |delta| <= b: tau_s = 0 (vung chet do ro)
%   ngoai vung chet: tau_s = f(delta -/+ b) + c*(w_m - w_l), f = 3 doan K1/K2/K3 cat tai T1/T2
tau_s_out = zeros(6, 1); tau_joint = zeros(6, 1);
tau_dist = tau_dist(:); q_m_rel = q_m_rel(:); w_m = w_m(:); q_sim = q_sim(:); w_sim = w_sim(:);
q_l_rel = q_sim - q_sim_init_rad(:);
b_eff = backlash_half_rad(:) * backlash_scale * backlash_enable;
for j = 1:6
    delta = q_m_rel(j) - q_l_rel(j);
    b = b_eff(j);
    if abs(delta) <= b
        ts_j = 0.0;
    else
        if delta > 0, d = delta - b; else, d = delta + b; end
        K1 = K1_t(j) * k_plant_scale; K2 = K2_t(j) * k_plant_scale; K3 = K3_t(j) * k_plant_scale;
        a = abs(d); s = sign(d);
        th1 = T1_t(j) / K1;
        if a <= th1
            f = K1 * d;
        else
            th2 = th1 + (T2_t(j) - T1_t(j)) / K2;
            if a <= th2
                f = s * (T1_t(j) + K2 * (a - th1));
            else
                f = s * (T2_t(j) + K3 * (a - th2));
            end
        end
        ts_j = f + c_nom(j) * (w_m(j) - w_sim(j));
    end
    tau_s_out(j) = ts_j;
    tau_joint(j) = ts_j - b_load(j) * w_sim(j) + tau_dist(j);
end
end
