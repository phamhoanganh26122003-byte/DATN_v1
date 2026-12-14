function [R_imu, p_imu, p_tcp, Jv_imu, Jw_imu, Jv_tcp] = compute_robot_kinematics(q_dh_rad, params)
%% COMPUTE_ROBOT_KINEMATICS Dong hoc thuan & Jacobian tai IMU va TCP (he World SolidWorks)

dq = q_dh_rad(:) - params.q_dh_cad0_rad(:);
r_cum = eye(3);
p_cum = zeros(3, 1);

p_j = zeros(3, 6);
a_j = zeros(3, 6);

for j = 1:6
    p_j(:, j) = r_cum * params.joint_points_cad0(j, :).' + p_cum;
    aj = r_cum * params.joint_axes_cad0(j, :).';
    a_j(:, j) = aj / norm(aj);

    r_rel = rodrigues_rot(a_j(:, j), dq(j));
    r_cum = r_rel * r_cum;
    p_cum = p_j(:, j) + r_rel * (p_cum - p_j(:, j));
end

R_imu = r_cum * params.R_imu_cad0;
p_imu = r_cum * params.p_imu_cad0 + p_cum;
p_tcp = r_cum * params.p_tcp_cad0 + p_cum;

Jv_imu = zeros(3, 6);
Jw_imu = zeros(3, 6);
Jv_tcp = zeros(3, 6);
for j = 1:6
    Jv_imu(:, j) = cross(a_j(:, j), p_imu - p_j(:, j));
    Jw_imu(:, j) = a_j(:, j);
    Jv_tcp(:, j) = cross(a_j(:, j), p_tcp - p_j(:, j));
end
end

function R = rodrigues_rot(axis, theta)
u = axis(:) / norm(axis(:));
K = [ 0, -u(3), u(2); u(3), 0, -u(1); -u(2), u(1), 0 ];
R = eye(3) + sin(theta) * K + (1.0 - cos(theta)) * (K * K);
end
