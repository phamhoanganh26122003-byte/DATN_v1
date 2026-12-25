function b7_ve_do_thi(kq, ten, thu_muc)
% BUOC 7 - Do thi rung dau but va xung bu u
f = figure('visible','off','position',[100 100 1100 760]); mau = [0.55 0.55 0.55; 0.10 0.45 0.80; 0.85 0.33 0.10]; nh = {'KHONG','LQR','LQG'};
subplot(2,1,1); hold on; grid on;
for m = 1:3, plot(kq{m}.t, sqrt(sum(kq{m}.rung_mm.^2,2)), 'color', mau(m,:)); end
ylabel('Rung dau but > 5 Hz (mm)'); legend(nh{:}); title(['Quy dao ' strrep(ten,'_',' ')]);
subplot(2,1,2); plot(kq{3}.t, kq{3}.u_buoc(:,1:5)); grid on; xlabel('t (s)'); ylabel('Xung bu u - LQG (buoc)'); legend('K1','K2','K3','K4','K5');
try, print(f, fullfile(thu_muc, ['rung_' ten '.png']), '-dpng', '-r110');
catch loi, fprintf('  Chua luu duoc anh rung_%s.png: %s\n', ten, loi.message); end    % Octave khong co man hinh thi bo qua anh, so lieu van dung
close(f);
end
