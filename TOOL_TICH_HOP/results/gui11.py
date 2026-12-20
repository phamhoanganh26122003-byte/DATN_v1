import tkinter as tk
from app import AppTichHop
r=tk.Tk()
r.withdraw()
try:
 u=AppTichHop(r,raise_errors=True)
 assert u.var_lqg_ghep.get() and not u.var_ilc.get() and not u.var_sim_bu_truoc.get()
 for c in 'HR':
    u.var_chuoi.set(c)
    u.ke_hoach=None
    u.quy_dao=None
    assert u.on_tao_va_xem() is not None
    print(c,u.quy_dao.meta['chuoi'])
    if c=='H':
        assert u.on_mo_phong_3_che_do() is not None
        print(u.var_rung_encoder_info.get())
        assert '5–40 Hz' in u.var_rung_encoder_info.get()
    else:
        print(u.on_so_sanh_rung()['file'])
finally:
 r.destroy()
