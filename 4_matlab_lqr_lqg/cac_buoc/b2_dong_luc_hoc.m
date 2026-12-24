function [M, G] = b2_dong_luc_hoc(p, q)
% BUOC 2b - Ma tran quan tinh M(q) va vecto trong luc G(q)
T = b2_dong_hoc(p, q); M = zeros(6); G = zeros(6,1); g = [0;0;-9.80665];
for i = 1:6
    Ri = T(1:3,1:3,i+1); com = T(1:3,4,i+1) + Ri*p.com{i}; I = Ri*p.I{i}*Ri.';
    Jv = zeros(3,6); Jw = zeros(3,6);
    for j = 1:i
        z = T(1:3,3,j); Jv(:,j) = cross(z, com - T(1:3,4,j)); Jw(:,j) = z;
    end
    M = M + p.m(i)*(Jv.'*Jv) + Jw.'*I*Jw;  G = G - p.m(i)*Jv.'*g;
end
M = (M + M.')/2;
end
