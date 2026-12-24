function T = b2_dong_hoc(p, q)
% BUOC 2a - Dong hoc thuan DH: T(:,:,j+1) = he toa do khau j (j = 0..6). T(1:3,4,7) = dau but (m).
T = zeros(4,4,7); T(:,:,1) = eye(4);
for j = 1:6
    c = cos(q(j)); s = sin(q(j)); ca = round(cos(p.alpha(j))); sa = round(sin(p.alpha(j)));
    T(:,:,j+1) = T(:,:,j)*[c -s*ca s*sa p.a(j)*c; s c*ca -c*sa p.a(j)*s; 0 sa ca p.d(j); 0 0 0 1];
end
end
