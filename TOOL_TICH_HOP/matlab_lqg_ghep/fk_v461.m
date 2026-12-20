function P = fk_v461(Q, hs)
%FK_V461  Dong hoc thuan DH v461 (m), vector hoa theo hang. Giong tcp_batch_v461 (Python).
n = size(Q, 1);
R = repmat(reshape(eye(3), 1, 9), n, 1);      % cot: R11 R21 R31 R12 R22 R32 R13 R23 R33
t = zeros(n, 3);
for j = 1:6
    c = cos(Q(:, j)); s = sin(Q(:, j));
    ca = cos(hs.DH_ALPHA(j)); sa = sin(hs.DH_ALPHA(j));
    a = hs.DH_A(j); d = hs.DH_D(j);
    X = R(:, 1:3); Y = R(:, 4:6); Z = R(:, 7:9);
    t = t + d * Z;
    if a ~= 0, t = t + a * (X .* c + Y .* s); end
    % R = R * Aj, Aj = [c -s*ca s*sa; s c*ca -c*sa; 0 sa ca]
    Xn = X .* c + Y .* s;
    Yn = X .* (-s * ca) + Y .* (c * ca) + Z * sa;
    Zn = X .* (s * sa) + Y .* (-c * sa) + Z * ca;
    R = [Xn, Yn, Zn];
end
P = t;
end
