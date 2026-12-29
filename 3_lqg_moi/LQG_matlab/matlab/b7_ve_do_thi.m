function b7_ve_do_thi(kq, ten, thu_muc, nh)
% Do thi rung dau but (KHONG, LQG) va xung bu STM32
f = figure('visible','off','position',[100 100 1100 760]); mau = [0.55 0.55 0.55; 0.85 0.33 0.10];
subplot(2,1,1); hold on; grid on;
for m = 1:2, plot(kq{m}.t, sqrt(sum(kq{m}.rung_mm.^2,2)), 'color', mau(m,:), 'linewidth', 0.7); end
ylabel('Rung dau but 5-40 Hz (mm)'); legend(nh{:}); title(['Mo phong - quy dao ' strrep(ten,'_',' ')]);
subplot(2,1,2); plot(kq{2}.t, kq{2}.u_buoc(:,1:5)); grid on; xlabel('t (s)'); ylabel('Xung bu STM32 (buoc)'); legend('K1','K2','K3','K4','K5');
print(f, fullfile(thu_muc, ['rung_' ten '.png']), '-dpng', '-r110'); close(f);
end
