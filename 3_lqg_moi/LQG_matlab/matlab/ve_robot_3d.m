function r = ve_robot_3d(p, q, r)
% Ve robot tu CAD that (robot_3d.mat: 29 chi tiet cua ban lap CTR-00) tai goc khop q (rad). Lan dau: r = ve_robot_3d(p,q); sau do goi lai voi r de cap nhat.
% CAD ve d1 = 131, d4 = 365 mm; robot that chot 134 va 373 mm (17/12/2026): hop so 1 va hop so 4 duoc keo dai 3 mm va 8 mm cho khit.
T = b2_dong_hoc(p, q);
if nargin < 3
    M = load(fullfile(fileparts(mfilename('fullpath')), 'robot_3d.mat')); hold on;
    for j = 0:6
        k = sprintf('%d', j); r.h(j+1) = hgtransform('Parent', gca);
        patch('Parent', r.h(j+1), 'Vertices', double(M.(['V' k])), 'Faces', double(M.(['F' k])), 'FaceVertexCData', double(M.(['C' k]))/255, 'FaceColor', 'flat', 'EdgeColor', 'none', 'FaceLighting', 'flat', 'AmbientStrength', 0.45, 'SpecularStrength', 0.15);
    end
    axis equal; grid on; view(40, 22); axis([-0.2 0.62 -0.32 0.32 -0.02 0.72]); xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)'); light('Position', [1.5 -2 2]); light('Position', [-2 1 1.5]);
end
for j = 0:6, set(r.h(j+1), 'Matrix', T(:,:,j+1)); end
end
