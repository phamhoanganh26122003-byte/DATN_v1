function P = giai_dare(A, B, Q, R)
% Giai Riccati roi rac bang thuat toan nhan doi (SDA) - khong can Control System Toolbox.
n = size(A,1); G = B*(R\B.'); G = (G+G.')/2; H = Q;
for k = 1:60
    W = eye(n) + G*H; V = W\A; Hn = H + A.'*H*V;
    G = G + A*(W\G)*A.'; A = A*V; Hn = (Hn+Hn.')/2; G = (G+G.')/2;
    if norm(Hn-H,'fro') <= 1e-14*norm(Hn,'fro'), H = Hn; break; end
    H = Hn;
end
P = H;
end
