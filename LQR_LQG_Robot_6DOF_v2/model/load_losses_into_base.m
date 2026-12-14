function load_losses_into_base(json_path, level)
%% LOAD_LOSSES_INTO_BASE  Nap tham so do ro + hao hut (dot D2) vao base workspace - Claude 2026-12-12
% level: 'nom' (mac dinh) | 'min' | 'max' | 'ideal' (tat hao hut, do ro = 0 -> trung mo hinh ly tuong)
% Goi SAU init_encoder_workspace_M2026 (can G_init, k_nom, backlash_scale, k_plant_scale trong base).
if nargin < 2, level = 'nom'; end
P = jsondecode(fileread(json_path));
if strcmp(level, 'ideal')
    v = P.matlab_vectors_nom;
    k = evalin('base', 'k_nom(:)');
    v.backlash_half_rad = zeros(6, 1); v.K1_t = k; v.K2_t = k; v.K3_t = k; v.T1_t = 1e9 * ones(6, 1); v.T2_t = 2e9 * ones(6, 1);
    v.tc_m = zeros(6, 1); v.eta_g = ones(6, 1); loss_en = 0;
else
    v = P.(['matlab_vectors_' level]); loss_en = 1;
end
f = {'backlash_half_rad','K1_t','K2_t','K3_t','T1_t','T2_t','tc_m','eta_g'};
for i = 1:numel(f), assignin('base', f{i}, v.(f{i})(:)); end
assignin('base', 'st_ratio', P.stribeck.static_over_coulomb);
assignin('base', 'w_s', P.stribeck.w_s_rad_s);
assignin('base', 'w_eps', P.stribeck.w_eps_rad_s);
assignin('base', 'loss_enable', loss_en);
% do lech tinh ban dau: delta_eq_0 = sign(G)*b + f^-1(G)  (thay cho G/k cua mo hinh tuyen tinh)
G = evalin('base', 'G_init(:)'); bs = evalin('base', 'backlash_scale'); kps = evalin('base', 'k_plant_scale');
d0 = zeros(6, 1);
for j = 1:6
    if abs(G(j)) > 1e-6
        K1 = v.K1_t(j) * kps; K2 = v.K2_t(j) * kps; K3 = v.K3_t(j) * kps; a = abs(G(j));
        if a <= v.T1_t(j), x = a / K1;
        elseif a <= v.T2_t(j), x = v.T1_t(j) / K1 + (a - v.T1_t(j)) / K2;
        else, x = v.T1_t(j) / K1 + (v.T2_t(j) - v.T1_t(j)) / K2 + (a - v.T2_t(j)) / K3;
        end
        d0(j) = sign(G(j)) * (v.backlash_half_rad(j) * bs + x);
    end
end
assignin('base', 'delta_eq_0', d0);
fprintf('[LOSS] muc=%s | do ro toan khe (arcmin) = %s | Tc = %s N.m | eta = %s\n', level, ...
    mat2str(round(v.backlash_half_rad(:)' * 2 * 10800 / pi, 2)), mat2str(v.tc_m(:)', 3), mat2str(v.eta_g(:)', 3));
end
