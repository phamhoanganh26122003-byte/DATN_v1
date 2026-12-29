function [tau_khop, tau_lx] = lo_xo_khop_c54(tau_nhieu, qm_rel, wm, q_sim, w_sim, q_sim0, kk, cc, b, fc)
%#codegen
% Khop dan hoi: lo xo + giam chan giua dong co va khau; ma sat nhot + kho phia khau. tau_nhieu: mo-men la.
tau_lx = kk(:).*(qm_rel(:) - (q_sim(:) - q_sim0(:))) + cc(:).*(wm(:) - w_sim(:));
tau_khop = tau_lx - b(:).*w_sim(:) - fc(:).*tanh(w_sim(:)/0.02) + tau_nhieu(:);
end
