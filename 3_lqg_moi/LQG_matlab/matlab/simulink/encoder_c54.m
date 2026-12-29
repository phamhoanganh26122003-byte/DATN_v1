function y = encoder_c54(qref_rel, xm, dq, dref, dm)
%#codegen
% Cam bien encoder: tre lenh -> encoder + luong tu 1 dem. qref_rel, xm (rad): goc dat (so voi dau quy dao), do lech goc dong co.
persistent RQ RX k
if isempty(k), RQ = zeros(6,64); RX = zeros(6,64); k = 0; end
i = mod(k,64) + 1; RQ(:,i) = qref_rel(:); RX(:,i) = xm(:); y = zeros(6,1);
for j = 1:6
    a = mod(k - dref(j), 64) + 1; b = mod(k - dm(j), 64) + 1;
    y(j) = floor((RQ(j,a) + RX(j,b))/dq(j) + 0.37)*dq(j);
end
k = k + 1;
end
