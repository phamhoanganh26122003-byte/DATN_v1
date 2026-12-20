function m = chi_so_rung(kq)
%CHI_SO_RUNG  Chi so giong Python (do_rung_encoder.phan_tich + nghiem_thu_lqg_ghep_34).
fs = 1000;
pd = kq.pd;
en = sqrt(sum(kq.e_tcp_mm .^ 2, 2));
m.TCP_RMS_mm = sqrt(mean(en(pd) .^ 2));
m.TCP_max_mm = max(en(pd));
eh = loc_butter(kq.e_tcp_mm, 5, 'high', fs);
m.rung_TCP_mm = sqrt(mean(sum(eh(pd, :) .^ 2, 2)));
eq = kq.q_enc - kq.qr; eq = eq - eq(1, :);
eqf = loc_butter(eq, [5 40], 'bandpass', fs);
m.rung_enc_khop_mrad = sqrt(mean(eqf .^ 2, 1)) * 1e3;
m.rung_enc_mrad = sqrt(sum(m.rung_enc_khop_mrad(1:5) .^ 2));   % J1..J5 (J6 = luong tu 1,57 mrad)
m.eqf = eqf; m.eh = eh; m.en = en;
end
