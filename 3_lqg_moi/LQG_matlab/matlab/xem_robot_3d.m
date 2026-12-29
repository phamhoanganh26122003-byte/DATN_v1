function xem_robot_3d(p, qd, kq, toc_do, tep_anh)
% Robot 3D viet lai quy dao vua mo phong. kq: ket qua mo_phong_lqg_moi (goc khau = quy dao + do lech mo phong). toc_do: 1 = thoi gian that.
% tep_anh (khong bat buoc): luu anh o cuoi quy dao, khong chay hoat hinh.
if nargin < 4 || isempty(toc_do), toc_do = 1; end
t = kq.t; Q = qd.q + kq.q_khau; n = numel(t); buoc = 20; i = 1:buoc:n; P = nan(numel(i), 3);
for k = 1:numel(i), T = b2_dong_hoc(p, Q(i(k),:)); if qd.but(i(k)), P(k,:) = T(1:3,4,7).'; end; end
if nargin > 4, f = figure('visible','off','position',[80 80 1000 800],'color','w'); else, f = figure('Name',['Robot 3D - ' qd.ten],'position',[80 80 1000 800],'color','w'); end
r = ve_robot_3d(p, Q(1,:)); z0 = min([P(:,3); 0]); g1 = min([P(:,1:2); 0.35 -0.1]) - 0.03; g2 = max([P(:,1:2); 0.45 0.1]) + 0.03;   % to giay vua net chu
axis([-0.2 max(0.62,g2(1)) min(-0.32,g1(2)) max(0.32,g2(2)) -0.02 0.72]); patch([g1(1) g2(1) g2(1) g1(1)], [g1(2) g1(2) g2(2) g2(2)], (z0-0.001)*ones(1,4), [0.98 0.97 0.92], 'EdgeColor', [0.6 0.6 0.6]);
h = plot3(P(1,1), P(1,2), P(1,3), 'r-', 'linewidth', 2); td = title('');
if nargin > 4
    set(h, 'XData', P(:,1), 'YData', P(:,2), 'ZData', P(:,3)+0.004); giua = find(qd.but, 1, 'last'); if isempty(giua), giua = n; end
    ve_robot_3d(p, Q(giua,:), r); set(td, 'String', ['Mo phong LQG - ' strrep(qd.ten,'_',' ')]); print(f, tep_anh, '-dpng', '-r90'); close(f); return;
end
t0 = tic;
while ishandle(f)
    k = min(numel(i), 1 + floor(toc(t0)*toc_do/(buoc*p.Ts)));
    ve_robot_3d(p, Q(i(k),:), r); set(h, 'XData', P(1:k,1), 'YData', P(1:k,2), 'ZData', P(1:k,3)+0.004); set(td, 'String', sprintf('%s   t = %.2f / %.2f s', strrep(qd.ten,'_',' '), t(i(k)), t(end))); drawnow;
    if k == numel(i), break; end
end
end
