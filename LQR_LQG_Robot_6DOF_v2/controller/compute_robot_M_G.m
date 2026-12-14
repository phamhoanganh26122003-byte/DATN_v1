function [M, G] = compute_robot_M_G(q_dh_rad, params)
%% COMPUTE_ROBOT_M_G Tinh chinh xac ma tran khoi luong M(q) (6x6) va mo-men trong luc G(q) (6x1)
% Don vi: M [kg*m^2], G [N*m], q_dh_rad [rad]. Bao gom tai ngoai neu payload_mass_kg > 0.

dq = q_dh_rad(:) - params.q_dh_cad0_rad(:);
r_cum = eye(3);
p_cum = zeros(3, 1);

p_j = zeros(3, 6);
a_j = zeros(3, 6);
c_l = zeros(3, 6);
i_l = zeros(3, 3, 6);
m_l = zeros(6, 1);

for j = 1:6
    p_j(:, j) = r_cum * params.joint_points_cad0(j, :).' + p_cum;
    aj = r_cum * params.joint_axes_cad0(j, :).';
    a_j(:, j) = aj / norm(aj);

    r_rel = rodrigues_rot(a_j(:, j), dq(j));
    r_cum = r_rel * r_cum;
    p_cum = p_j(:, j) + r_rel * (p_cum - p_j(:, j));

    ld = params.links.(sprintf('Link%d', j));
    m_l(j) = ld.mass_kg;
    c_l(:, j) = r_cum * ld.com_world0_m + p_cum;
    i_l(:, :, j) = r_cum * ld.inertia_world0_kgm2 * r_cum.';
end

M = zeros(6, 6);
G = zeros(6, 1);
g_w = params.g_world(:);
for i = 1:6
    jv = zeros(3, 6);
    jw = zeros(3, 6);
    for j = 1:i
        jv(:, j) = cross(a_j(:, j), c_l(:, i) - p_j(:, j));
        jw(:, j) = a_j(:, j);
    end
    M = M + m_l(i) * (jv.' * jv) + (jw.' * i_l(:, :, i) * jw);
    for j = 1:i
        G(j) = G(j) - m_l(i) * dot(g_w, jv(:, j));
    end
end

if isfield(params, 'payload_mass_kg') && params.payload_mass_kg > 1e-8
    m_p = double(params.payload_mass_kg);
    I_p_loc = diag(double(params.payload_moi_diag(:)));
    R_imu = r_cum * params.R_imu_cad0;
    p_imu = r_cum * params.p_imu_cad0 + p_cum;
    I_p_w = R_imu * I_p_loc * R_imu.';
    jv_p = zeros(3, 6);
    jw_p = zeros(3, 6);
    for j = 1:6
        jv_p(:, j) = cross(a_j(:, j), p_imu - p_j(:, j));
        jw_p(:, j) = a_j(:, j);
    end
    M = M + m_p * (jv_p.' * jv_p) + (jw_p.' * I_p_w * jw_p);
    for j = 1:6
        G(j) = G(j) - m_p * dot(g_w, jv_p(:, j));
    end
end

M = 0.5 * (M + M.');
end

function R = rodrigues_rot(axis, theta)
u = axis(:) / norm(axis(:));
K = [ 0, -u(3), u(2); u(3), 0, -u(1); -u(2), u(1), 0 ];
R = eye(3) + sin(theta) * K + (1.0 - cos(theta)) * (K * K);
end
