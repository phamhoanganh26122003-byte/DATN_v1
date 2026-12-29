function [b, tt] = lqr_nhin_truoc(p, so, t, q, qm, but, ts)
% LQG MOI, PHAN 1 - LQR NHIN TRUOC: tinh truoc phan bu b(t) cho CA BAI, cong thang vao quy dao gui STM32. Chuyen tu tich_hop/b_lap_lich/lq_nhin_truoc.py (tinh_bu).
% An: b_k (xung, khop 1..5) o moi nut 20 ms. Sai so dau but cua robot r: e_r(t) = J(t)*(y_r + T_r b)(t). Tim b lam nho nhat
%   TB_r tich phan w2*( |loc 5-40 Hz cua e_r|^2 + lam*(e_r vuong goc net)^2 + mu*|e_r|^2 ) dt + rho*tong|b_k|^2 + rd*tong|b_k+1 - 2b_k + b_k-1|^2
% trong gioi han gia toc dong co va khong khop nao doi chieu them. Bai toan bac hai: gradient lien hop, tien dieu kien la Hesse dang bang
% (khu tu nut cuoi ve nut dau = de quy Riccati). r: 16 robot lech thong so quanh ban nhan dang tu 12 log that 24/12/2026 (so.RB_*).
% t (m nut, s), q = lenh goc, qm = goc muon toi (m x 6, rad), but (0/1). Ra: b (m x 6, rad), 0 o hai dau va khop 6.
if nargin < 7, ts = struct(); end
md = struct('lam',.3,'mu',.1,'rho',5,'rd',500,'nhac_but',.1,'he_gia_toc',.92,'vong',6,'robot',16); f = fieldnames(ts); for i = 1:numel(f), md.(f{i}) = ts.(f{i}); end; ts = md;
P = bai_toan(p, so, t(:), q, qm, but(:), ts); x0 = P.x0(:,1:5); m = P.m; h2 = .02^2*4000; [~, a0] = dong_hoc(t, x0);
gh = max(ts.he_gia_toc*P.gia_toc(1:5), a0(1:5) + .05); khong = false(m,5); D0 = false(m-1,5); dich = zeros(m,5);
b = giai(P, [], D0, khong, dich, ts.vong, 3e-3);
for lan = 1:2, P = them_ma_sat(P, x0 + b); b = giai(P, b, D0, khong, dich, 4, 3e-3); end          % ma sat dao dau theo duong DA bu
dao = D0; gt = khong; dx0 = sign(round(diff(x0)*1e6)/1e6);
for lan = 1:2                                                                                    % rang buoc dang cham: dua vao lai bai toan
    y = x0 + b; mdao = (dx0.*diff(y) < -1e-3) & ~dao; a = [zeros(1,5); 2*y(2:end-1,:) - y(1:end-2,:) - y(3:end,:); zeros(1,5)]; mg = abs(a) > repmat(gh*h2,m,1) & ~gt;
    if ~any(mg(:)) && ~any(mdao(:)), break; end
    dao = dao | mdao; gt = gt | mg; z = sign(a).*repmat(gh*h2*.97,m,1); dich(mg) = z(mg); b = giai(P, b, dao, gt, dich, 3, 1e-2);
end
y = khong_dao_them(x0, x0 + b); d = y - x0;
if max(max(abs(d([2 end-1],:)))) > 1                                                             % dau va cuoi bai khac tu the (tool luon di HOME -> HOME): cho phan bu tat dan 0,5 s o hai dau, khoi cat dot ngot
    w = min(max(min(t, t(end)-t)/.5,0),1); y = x0 + d.*(w.^2.*(3-2*w));
end
for lan = 1:12                                                                                   % chot chan cuoi: con vuot thi lam muot phan bu
    [~, a] = dong_hoc(t, y); if ~any(a > gh), break; end
    b = y - x0; b(2:end-1,:) = .25*b(1:end-2,:) + .5*b(2:end-1,:) + .25*b(3:end,:); y = khong_dao_them(x0, x0 + b);
end
b = [(y - x0).*repmat(P.D5,m,1), zeros(m,1)]; b([1 end],:) = 0; [v, a] = dong_hoc(t, P.x0 + b./repmat(p.dq,m,1)); tt = struct('v',v,'a',a,'bu_max_xung',max(abs(b))./p.dq);
assert(all(isfinite(b(:))) && max(tt.bu_max_xung) <= 120, 'Phan bu LQR nhin truoc bat thuong (lon nhat %.0f xung).', max(tt.bu_max_xung));
end

% ---------------- dung bai toan ----------------
function P = bai_toan(p, so, t, q, qm, but, ts)
P.ts = ts; P.t = t; P.m = numel(t); P.D5 = p.dq(1:5); D5 = P.D5; P.gia_toc = [6 25 30 30 29 4]; T = t(end); DT = 4;          % vong/s2: gioi han an toan dong co cua tool
n = round(T*1000/DT) + 150; P.n = n; x = (0:n-1).'*DT*1e-3; xc = min(x,T); tr = x < T; P.xc = xc; P.tr = tr; P.i = min(max(round(t*1000/DT),0),n-1) + 1;
N = n + 625; while any(factor(N) > 5) || mod(N,2), N = N + 1; end; P.N = N; f = (0:N/2).'/(N*DT*1e-3); P.nf = sum(f <= 70); P.f = f(1:P.nf); w = 2i*pi*P.f; P.w = w;
P.x0 = q./repmat(p.dq,P.m,1); [P.p, v, a] = spl(t, P.x0, xc); v = v.*repmat(tr,1,6); a = a.*repmat(tr,1,6); vr = v.*repmat(p.dq,n,1);
qr = pchip(t.', qm.', xc.').'; c = dau_but(p, qr); J = jac(p, qm).*reshape(D5,1,1,5); P.Jn = J; k = min(floor(x/.02),P.m-2) + 1; g = min(max(x/.02 - (k-1),0),1); P.J = J(k,:,:).*(1-g) + J(k+1,:,:).*g;     % um/xung
viet = interp1(t, but, xc) > .5; if mean(viet) <= .03, viet(:) = true; end
h = .5 - .5*cos(2*pi*(1:31).'/32); h = h/sum(h); z = conv([repmat(double(viet(1)),15,1); double(viet); repmat(double(viet(end)),15,1)], h, 'valid'); P.w2 = ts.nhac_but + (1-ts.nhac_but)*min(max(z,0),1);
u = [gradient(c(:,1)), gradient(c(:,2))]; l = sqrt(sum(u.^2,2)); u = u./max(l,1e-9); P.phap = [u(:,2), -u(:,1), zeros(n,1)].*(l > 1e-8);
ii = unique([1:15:n, n]); Mk = zeros(numel(ii),36); gk = zeros(numel(ii),6); for i = 1:numel(ii), [M,G] = b2_dong_luc_hoc(p, qr(ii(i),:)); Mk(i,:) = M(:).'; gk(i,:) = G.'; end
Mq = reshape(interp1(ii.', Mk, (1:n).'), n, 6, 6); G = interp1(ii.', gk, (1:n).'); P.Mq = Mq(:,:,1:5).*reshape(D5,1,1,5); aq = a.*repmat(p.dq,n,1); qt = nhan(Mq, aq) + G - G(1,:);
P.Dv = p.b(1:5).*D5; P.Dc = p.fc(1:5)./cosh(min(max(vr(:,1:5)/.02,-30),30)).^2/.02.*D5; iv = find(viet); qd = qr(iv(floor(numel(iv)/2)+1),:); [Md,~] = b2_dong_luc_hoc(p, qd);
FG = (0:.1:70).'; wg = 2i*pi*FG; f1 = (0:3:round(70*8.192)).'/8.192; f1 = f1(f1 <= 70); vao = ft(P, [P.p(:,1:5).*D5, -qt, -vr(:,1:5).*p.b(1:5), -p.fc(1:5).*tanh(vr(:,1:5)/.02)]); R = min(ts.robot,size(so.RB_wn,1)); P.R = R; P.KT = cell(1,R); P.y0 = cell(1,R); S1 = 0;
zms = zeros(n,5); for j = 1:5, zms(:,j) = z_ma_sat(P.p(:,j) - P.p(1,j), so.RB_ms_xs(1,j)); end; P.zms = zms; P.b_ms = so.RB_ms_b; P.xs = so.RB_ms_xs(1,:);
for r = 1:R
    pr = p; pr.wn = p.wn.*so.RB_wn(r,:); s = b3_mo_hinh_ghep(pr, qd, so.RB_m(r), so.RB_ks(r)); [V,W] = eig(s.A); W = diag(W); Z = exp(wg*1e-3); H = V\[s.Bn(:,1:5) s.Bo(:,1:5) s.E]; nen = 1./(Z - W.'); HH = zeros(numel(FG),5,16);
    for i = 1:5, HH(:,i,:) = nen*(V(6+i,:).'.*H); end
    Gi = HH(:,:,1:5) + HH(:,:,6:10)./Z; Gt = HH(:,:,11:16).*exp(-wg*so.RB_lag(r)*1e-3); w1 = so.RB_w1(r);
    D = [w1^2./(wg.^2 + 1.5*w1*wg + w1^2).*exp(wg*.003), exp(-wg*[-2.34 -1 -1.45 -2.53]*1e-3)]; KD = Gi.*reshape(D-1,[],1,5);                       % khop 1: driver loc lenh bac hai w1, tat dan 0,75; khop 2..5: tre do that so voi 3 ms
    P.KT{r} = noi(FG, cat(3, KD, Gt*so.RB_m(r), Gt(:,:,1:5), Gt(:,:,1:5)*so.RB_fr(r)), P.f); P.Gi{r} = noi(FG, Gi, P.f);
    P.y0{r} = ift(P, tich(P.KT{r}, vao) + tich(P.Gi{r}, ft(P, -zms.*P.b_ms(r,:).*D5)))./D5 + P.p(:,1:5) - qr(:,1:5)./D5;
    Tm = KD;                                                                                   % dap ung khau theo phan bu, ke ca luc quan tinh va ma sat do phan bu gay ra
    for ia = 1:5, for ij = 1:6, Tm(:,:,ia) = Tm(:,:,ia) - Gt(:,:,ij).*(so.RB_m(r)*Md(ij,ia)*wg.^2 + (ij == ia)*(p.b(ij) + 4*so.RB_fr(r)*p.fc(ij))*wg); end; end
    Tm = Tm.*reshape(D5,1,1,5)./reshape(D5,1,5,1) + reshape(eye(5),1,5,5); X = reshape(permute(noi(FG,Tm,f1),[1 3 2]), numel(f1), 5, 5); S1 = S1 + reshape(conj(X), [], 25).*reshape(X, [], 1, 25)/R;     % X(f,a,i)
end
P.y00 = P.y0; ph = zeros(8192,1); e = zeros(49,1); e(25) = 1; xk = (-480:480).'; ph(mod(xk,8192)+1) = spl((-24:24).'*20, e, xk); ph = real(fft(ph)); P.phi = interp1((0:4096).'/8.192, ph(1:4097), P.f)/DT; ph1 = ph(1:3:3*numel(f1)); P.bp = bp(so, P.f);
P.R1 = tuong_quan(f1, S1, ph1.^2.*bp(so,f1).^2/DT); P.R2 = tuong_quan(f1, S1, ph1.^2/DT); P.AB = hesse(P);
end

function R = tuong_quan(f, S, W)
l = 0:25; Q = cos(2*pi*f*l*.02).*W*(2/8192*3); Qi = -sin(2*pi*f*l*.02).*W*(2/8192*3); Q(1,:) = Q(1,:)/2; Qi(1,:) = Qi(1,:)/2; S = reshape(S, numel(f), 625); R = reshape(Q.'*real(S) - Qi.'*imag(S), 26, 5, 5, 5, 5).*(1 - l.'/26);    % R(l, a, i, b, j)
end

function H = hesse(P)
m = P.m; w = sqrt(P.w2(P.i)); J = P.Jn.*w; Pn = squeeze(sum(J.*P.phap(P.i,:),2)); I = {}; K = {}; V = {}; ts = P.ts;
for l = 0:25
    A = J(1:m-l,:,:); B = J(1+l:m,:,:); g = zeros(m-l,25); gp = g; for i = 1:5, for j = 1:5, g(:,i+5*(j-1)) = sum(A(:,:,i).*B(:,:,j),2); gp(:,i+5*(j-1)) = Pn(1:m-l,i).*Pn(1+l:m,j); end; end
    x = reshape(permute(P.R1(l+1,:,:,:,:) + ts.mu*P.R2(l+1,:,:,:,:),[3 5 2 4 1]),25,25); y = ts.lam*reshape(permute(P.R2(l+1,:,:,:,:),[3 5 2 4 1]),25,25); Z = g*x + gp*y; k = (0:m-l-1).';
    for a = 1:5, for c = 1:5
        if l == 0, I{end+1} = 5*k+a; K{end+1} = 5*k+c; V{end+1} = Z(:,a+5*(c-1)); else, I{end+1} = [5*k+a; 5*(k+l)+c]; K{end+1} = [5*(k+l)+c; 5*k+a]; V{end+1} = repmat(Z(:,a+5*(c-1)),2,1); end %#ok<AGROW>
    end; end
end
H = sparse(vertcat(I{:}), vertcat(K{:}), vertcat(V{:}), 5*m, 5*m); H = (H + H.')/2;
end

% ---------------- giai ----------------
function b = giai(P, b, dao, gt, dich, vong, sai)
ts = P.ts; m = P.m; big = 300*full(mean(diag(P.AB))); giu = false(m,5); giu([1 end],:) = true; x0 = P.x0(:,1:5); tv = @(A) reshape(A.',[],1);
D1 = kron(spdiags([-ones(m-1,1) ones(m-1,1)],[0 1],m-1,m), speye(5)); D2 = kron([sparse(1,m); -spdiags([ones(m-2,1) -2*ones(m-2,1) ones(m-2,1)],0:2,m-2,m); sparse(1,m)], speye(5));
C1 = big*D1.'*spdiags(double(tv(dao)),0,5*(m-1),5*(m-1))*D1; C2 = big*D2.'*spdiags(double(tv(gt)),0,5*m,5*m)*D2; Q = ts.rho*speye(5*m) + ts.rd*(D2.'*D2) + C1 + C2; H = P.AB + Q; H = H + spdiags(1e6*full(max(diag(P.AB)))*double(tv(giu)),0,5*m,5*m); H = (H + H.')/2;
[L, hong] = chol(H, 'lower'); assert(hong == 0, 'Hesse khong xac dinh duong'); ve = @(z) reshape(z,5,m).'; K = @(g) (~giu).*ve(L.'\(L\tv(g)));                                             % L: phan ra Riccati dang bang
c0 = ve(C1*tv(x0) + big*(D2.'*(tv(gt).*(D2*tv(x0) - tv(dich))))); phu = @(b) ve(Q*tv(b)); A = @(d) (~giu).*(dao_ham(P, them(P,d)) + phu(d));
if isempty(b), b = zeros(m,5); end
if any(b(:)), Y = them(P,b); for r = 1:P.R, Y{r} = Y{r} + P.y0{r}; end; else, Y = P.y0; end
r = -(~giu).*(dao_ham(P, Y) + phu(b) + c0); z = K(r); d = z; rz = sum(r(:).*z(:)); r0 = rz;
for i = 1:vong
    if rz <= 0, break; end
    Ad = A(d); al = rz/sum(d(:).*Ad(:)); b = b + al*d; r = r - al*Ad; z = K(r); rn = sum(r(:).*z(:)); if rn < sai^2*r0, break; end
    d = z + rn/rz*d; rz = rn;
end
end

function Y = them(P, b)                                  % lech khop them vao do phan bu b (xung o nut), tung robot
[c, v, a] = spl(P.t, b, P.xc); v = v.*P.tr; a = a.*P.tr; X = ft(P, [c.*P.D5, -nhan(P.Mq,a), -v.*P.Dv, -v.*P.Dc]); Y = cell(1,P.R); for r = 1:P.R, Y{r} = ift(P, tich(P.KT{r}, X))./P.D5 + c; end
end

function g = dao_ham(P, Y)                               % dao ham cua tieu chuan theo b (chuyen vi cua them)
Z = 0; X = 0; ts = P.ts; Jt = permute(P.J,[1 3 2]);
for r = 1:P.R
    e = nhan(P.J, Y{r}); d = ift(P, P.bp.*ft(P, P.w2.*ift(P, P.bp.*ft(P, e)))) + P.w2.*(ts.lam*sum(e.*P.phap,2).*P.phap + ts.mu*e); U = ft(P, nhan(Jt, d)); Z = Z + U/P.R; U = U./P.D5; V = zeros(P.nf,21); for c = 1:21, V(:,c) = sum(conj(P.KT{r}(:,:,c)).*U,2); end; X = X + V/P.R;
end
Z = Z + X(:,1:5).*P.D5 - ft(P, nhan(permute(P.Mq,[1 3 2]), ift(P, X(:,6:11)))).*P.w.^2 + ft(P, ift(P,X(:,12:16)).*P.Dv + ift(P,X(:,17:21)).*P.Dc).*P.w; g = ift(P, Z.*P.phi); g = g(P.i,:);
end

function P = them_ma_sat(P, y)                           % ma sat dao dau theo duong da bu y, khong phai duong goc
x = spl(P.t, y, P.xc); dz = zeros(P.n,5); for j = 1:5, dz(:,j) = z_ma_sat(x(:,j) - x(1,j), P.xs(j)) - P.zms(:,j); end
F = ft(P, dz.*P.D5); for r = 1:P.R, P.y0{r} = P.y00{r} + ift(P, tich(P.Gi{r}, -F.*P.b_ms(r,:)))./P.D5; end
end

% ---------------- rang buoc ----------------
function [v, a] = dong_hoc(t, x)                         % toc do, gia toc dong co lon nhat (vong/s, vong/s2)
[~, v, a] = spl(t, x/4000, (0:1e-3:t(end)).'); v = max(abs(v)); a = max(abs(a));
end

function y = khong_dao_them(x0, y)                       % chi cho doi chieu o nhung nut ma quy dao goc doi chieu
for j = 1:5
    d = sign(round(diff(x0(:,j))*1e6)); i = find(d); if isempty(i), continue; end
    c = i(1:end-1); c = i(find(d(i(2:end)) ~= d(c)) + 1); cat_ = [1; c; numel(d)+1]; n = numel(cat_)-1; Z = cell(n,1); C = zeros(n,1);
    for k = 1:n, u = d(cat_(k):cat_(k+1)-1); C(k) = u(find(u,1)); Z{k} = C(k)*don_dieu(C(k)*y(cat_(k):cat_(k+1),j)); end
    Z{1} = C(1)*max(C(1)*Z{1}, C(1)*x0(1,j)); Z{n} = C(n)*min(C(n)*Z{n}, C(n)*x0(end,j));
    for k = 1:n, y(cat_(k)+1:cat_(k+1)-1,j) = Z{k}(2:end-1); end
    y([1 end],j) = x0([1 end],j); for k = 1:n-1, y(cat_(k+1),j) = C(k)*max(C(k)*Z{k}(end), C(k)*Z{k+1}(1)); end
end
end

function z = don_dieu(y)                                 % hoi quy don dieu tang (gop khoi)
v = zeros(size(y)); w = v; n = 0;
for i = 1:numel(y), n = n + 1; v(n) = y(i); w(n) = 1; while n > 1 && v(n-1) > v(n), v(n-1) = (v(n-1)*w(n-1) + v(n)*w(n))/(w(n-1) + w(n)); w(n-1) = w(n-1) + w(n); n = n - 1; end; end
z = zeros(size(y)); k = 0; for i = 1:n, z(k+1:k+w(i)) = v(i); k = k + w(i); end
end

% ---------------- phep tinh chung ----------------
function Y = ft(P, y)
k = P.N - P.n; d = min(floor(k/2),375); w = linspace(1,0,k-d).'; Y = fft([y; repmat(y(end,:),d,1); y(end,:).*w + y(1,:).*flipud(w)]); Y = Y(1:P.nf,:);
end
function y = ift(P, Y), X = zeros(P.N, size(Y,2)); X(1:P.nf,:) = Y; X(1,:) = real(X(1,:)); X(P.N:-1:P.N-P.nf+2,:) = conj(Y(2:end,:)); y = real(ifft(X)); y = y(1:P.n,:); end
function y = nhan(M, x), y = zeros(size(M,1),size(M,2)); for j = 1:size(M,3), y = y + M(:,:,j).*x(:,j); end; end
function Y = tich(K, X), Y = zeros(size(K,1),size(K,2)); for c = 1:size(K,3), Y = Y + K(:,:,c).*X(:,c); end; end
function Y = noi(x, K, xi), s = size(K); Y = reshape(interp1(x, reshape(K,s(1),[]), xi), [numel(xi) s(2:end)]); end
function a = bp(so, f), z = exp(-2i*pi*max(f,1e-9)/1000); h = 1; for i = 1:4, h = h.*(so.SOS(i,1) + so.SOS(i,2)*z + so.SOS(i,3)*z.^2)./(1 + so.SOS(i,5)*z + so.SOS(i,6)*z.^2); end; a = abs(h).^2; end
function [y, v, a] = spl(t, x, xi)                       % spline bac ba, van toc 0 o hai dau
c = size(x,2); pp = spline(t(:).', [zeros(1,c); x; zeros(1,c)].'); y = lay(pp,xi,c); if nargout < 2, return; end
[br,co,~,~,d] = unmkpp(pp); p1 = mkpp(br, [3*co(:,1) 2*co(:,2) co(:,3)], d); p2 = mkpp(br, [6*co(:,1) 2*co(:,2)], d); v = lay(p1,xi,c); a = lay(p2,xi,c);
end
function y = lay(pp, xi, c), y = ppval(pp, xi(:).'); if c > 1, y = y.'; else, y = y(:); end; end
function X = dau_but(p, Q)
n = size(Q,1); R = repmat(reshape(eye(3),1,3,3),n,1); X = zeros(n,3);
for j = 1:6
    c = cos(Q(:,j)); s = sin(Q(:,j)); ca = round(cos(p.alpha(j))); sa = round(sin(p.alpha(j))); a = R(:,:,1).*c + R(:,:,2).*s; y = -R(:,:,1).*s + R(:,:,2).*c; X = X + p.a(j)*a + p.d(j)*R(:,:,3); z = R(:,:,3); R = cat(3, a, y*ca + z*sa, -y*sa + z*ca);
end
end
function J = jac(p, Q), J = zeros(size(Q,1),3,5); for j = 1:5, e = zeros(1,6); e(j) = 1e-5; J(:,:,j) = (dau_but(p,Q+e) - dau_but(p,Q-e))/2e-5*1e6; end; end
