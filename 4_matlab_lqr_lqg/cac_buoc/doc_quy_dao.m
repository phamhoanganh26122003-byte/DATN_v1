function qd = doc_quy_dao(ten)
% Doc quy dao khop: cot t_s, q1..q6 (do), but_xuong (0/1), buoc 20 ms, di tu HOME -> viet -> HOME
d = dlmread(fullfile(fileparts(fileparts(mfilename('fullpath'))), 'du_lieu', ['quy_dao_' ten '.csv']), ',', 1, 0);
qd.t = d(:,1); qd.q = d(:,2:7)*pi/180; qd.but = d(:,8) > 0.5; qd.ten = ten;
end
