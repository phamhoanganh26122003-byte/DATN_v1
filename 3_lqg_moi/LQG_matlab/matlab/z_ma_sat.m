function z = z_ma_sat(p, xs)
% Trang thai ma sat dao chieu -1..1 (mo hinh Dahl) theo duong di p (xung), hanh trinh xs: dz/dx = can(1 - z)/xs, nghiem kin tren tung doan mot chieu.
n = numel(p); z = zeros(n,1); d = sign(diff(p(:))); i = find(d); if isempty(i), return; end
z0 = 0; c = [1; i(find(d(i(2:end)) ~= d(i(1:end-1))) + 1); n]; k = 1;
for s = 1:numel(c)-1
    a = c(s); b = c(s+1); while k < numel(i) && i(k) < a, k = k + 1; end
    g = d(i(k)); h = max(0, sqrt(max(0,1-g*z0)) - g*(p(a:b) - p(a))/(2*xs)); z(a:b) = g*(1 - h(:).^2); z0 = z(b);
end
end
