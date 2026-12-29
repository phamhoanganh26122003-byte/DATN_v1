function dw = dong_co_c54(u, qref_rel, dq_ref, ddq_ref, wm, qm_rel, tau_lx, wn, zz, Jm, lech0, G0)
%#codegen
% Driver HBS57 (vong kin vi tri bac 2) + quan tinh truyen dong. qm_rel: goc dong co quy ve khau, so voi goc khau dau quy dao.
dw = wn(:).^2.*(qref_rel(:) + u(:) + lech0(:) - qm_rel(:)) + 2*zz(:).*wn(:).*(dq_ref(:) - wm(:)) + ddq_ref(:) - (tau_lx(:) - G0(:))./Jm(:);
end
