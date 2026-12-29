function q = dong_hoc_nguoc(p, xyz, rpy)
% Dong hoc nguoc giai tich 6 bac: xyz (n x 3, m, mui but trong he robot, z = 0 la mat giay), rpy (n x 3, rad, R = Rz(yaw)*Ry(pitch)*Rx(roll), cung quy uoc voi tool).
% Khong co rpy -> but thang dung (roll = 180 do). Nhanh khuyu len, co tay q5 < 0 (nhu tu the HOME) -> q (n x 6, rad), lien tuc theo thoi gian.
n = size(xyz,1); if nargin < 3 || isempty(rpy), rpy = repmat([pi 0 0], n, 1); end
q = zeros(n,6);
for k = 1:n
    c = cos(rpy(k,:)); s = sin(rpy(k,:));
    R = [c(3) -s(3) 0; s(3) c(3) 0; 0 0 1]*[c(2) 0 s(2); 0 1 0; -s(2) 0 c(2)]*[1 0 0; 0 c(1) -s(1); 0 s(1) c(1)];
    w = xyz(k,:).' - p.d(6)*R(:,3); r = hypot(w(1), w(2)) - p.a(1); h = w(3) - p.d(1); D2 = r^2 + h^2; D = sqrt(D2);   % tam co tay
    cg = (p.a(2)^2 + p.d(4)^2 - D2)/(2*p.a(2)*p.d(4)); cb = (p.a(2)^2 + D2 - p.d(4)^2)/(2*p.a(2)*D);
    if abs(cg) > 1 || abs(cb) > 1, error('Diem %d (X %.1f, Y %.1f, Z %.1f mm) nam ngoai tam voi cua robot.', k, 1000*xyz(k,:)); end
    q(k,1) = atan2(w(2), w(1)); q(k,3) = acos(cg) - pi/2; q(k,2) = atan2(h, r) + acos(cb);
    T = b2_dong_hoc(p, q(k,:)); W = T(1:3,1:3,4).'*R;        % W = Rz(q4)*Ry(q5)*Rz(q6)
    q(k,5) = -atan2(hypot(W(1,3), W(2,3)), W(3,3)); q(k,4) = atan2(-W(2,3), -W(1,3)); q(k,6) = atan2(-W(3,2), W(3,1));
end
q = unwrap(q);
end
