function outdir = chay_test(filePath, modeChoice)
% CHAY_TEST  Mo hop thoai chon file quy dao (Excel/CSV) va chay mo phong / so sanh.
%   Cach dung nhanh trong Command Window (khi dang o thu muc goc LQR_LQG_Robot_6DOF_v2):
%     chay_test                 -> mo hop thoai chon che do + chon file Excel/CSV
%     chay_test('file.xlsx')    -> chon che do cho file chi dinh
%     chay_test('file.xlsx', 1) -> modeChoice: 0 = 1 ca LQG | 1 = 2 ca (LQG vs Khong bu) | 3 = 4 ca

root = fileparts(mfilename('fullpath'));
outdir = '';

if nargin < 2 || isempty(modeChoice)
    opts = { ...
        '2 ca: So sanh LQG vs Khong bu (khuyen nghi)', ...
        '1 ca: Chi chay LQG', ...
        '4 ca: Khong bu / LQG / LQG+FF vat ly / LQG+FF nhan dang'};
    vals = {'1', '', '3'};
    [idx, ok] = listdlg( ...
        'Name', 'Chon che do mo phong', ...
        'PromptString', 'Chon kieu chay:', ...
        'SelectionMode', 'single', ...
        'InitialValue', 1, ...
        'ListSize', [380 90], ...
        'ListString', opts);
    if ~ok
        disp('Da huy.');
        return;
    end
    ss = vals{idx};
else
    if isnumeric(modeChoice)
        if modeChoice == 0
            ss = '';
        else
            ss = num2str(modeChoice);
        end
    else
        ss = char(string(modeChoice));
    end
end

if nargin < 1 || isempty(filePath)
    startDir = fullfile(root, 'sim');
    if ~isfolder(startDir), startDir = root; end
    [f, p] = uigetfile({'*.xlsx;*.xlsm;*.xls;*.csv', 'File quy dao (*.xlsx, *.csv)'}, ...
        'Chon file quy dao (bam Cancel de huy)', startDir);
    if isequal(f, 0)
        disp('Da huy.');
        return;
    end
    filePath = fullfile(p, f);
else
    assert(isfile(filePath), 'Khong tim thay file quy dao: %s', filePath);
end

[~, stem] = fileparts(filePath);
ten = regexprep(stem, '[^A-Za-z0-9_-]', '_');
if isempty(ten), ten = 'quy_dao'; end
outdir = fullfile(root, 'results', [char(datetime('now', 'Format', 'yyyyMMdd_HHmmss')) '_test_' ten]);

setenv('V2_SO_SANH', ss);
addpath(fullfile(root, 'sim'));
fprintf('Bat dau chay: %s (V2_SO_SANH=''%s'')\nThu muc ket qua: %s\n', filePath, ss, outdir);
v2_entry('quy_dao', outdir, filePath);

if isfile(fullfile(outdir, 'XONG_OK.txt'))
    fprintf('HOAN TAT! Ket qua luu tai: %s\n', outdir);
    if ispc
        try, winopen(outdir); catch, end
    end
else
    warning('Chay ket thuc nhung khong thay XONG_OK.txt. Kiem tra trong: %s', outdir);
end
end
