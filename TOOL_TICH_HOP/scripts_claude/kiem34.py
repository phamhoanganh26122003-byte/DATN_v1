r"""Chạy 12 bài qua compose_text (đủ cổng v2_2 như giao diện): python chay_12_bai.py NHAN "{cấu hình ghi đè}" [B1 B2 ...]
Cần TOOL_THU_PHAP_V26_AG\tools\chay_12_bai_v33.py (đường dẫn đổi bằng biến CHAY12)."""
import json, os, sys, time
from pathlib import Path
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"; sys.dont_write_bytecode = True
os.environ["MPLBACKEND"] = "Agg"
from unittest import mock as _m
for _n in ("tkinter", "tkinter.ttk", "tkinter.filedialog", "tkinter.messagebox", "tkinter.font", "tkinter.scrolledtext", "serial", "serial.tools", "serial.tools.list_ports"):
    try:
        __import__(_n)
    except Exception:
        sys.modules[_n] = _m.MagicMock()

import sys, json, time
from pathlib import Path
TOOL=Path("/home/claude/w/V40_DANG_LAM/THU_PHAP_ROBOT/CHUONG_TRINH"); sys.path.insert(0,str(TOOL))
from core.robot_compose import compose_text
out=Path(sys.argv[1]); res={}
for ch in sys.argv[2:]:
    t0=time.time(); od=TOOL/"outputs"/"_ghep_chu"/f"K34_{ord(ch[0]):05X}_{len(ch)}"
    try:
        compose_text(TOOL, ch, layout={"letter_height_mm":40.0,"sheet":"A4","sheet_orientation":"landscape"}, check_ik=True, out_dir=od)
        m=json.loads((od/"ghep_chu_manifest.json").read_text("utf-8")); rows=[]
        for p in (m.get("parts") or []):
            fea=p.get("feasibility") or {}; rows.append(dict(b3x=fea.get("accuracy_b3x"), b1=p.get("accuracy_b1_part") or fea.get("accuracy_b1")))
        res[ch]=dict(parts=rows, s=round(time.time()-t0,1), tokens=[L.get("token") for L in (m.get("robot",{}).get("path_select") or [])])
    except Exception as e:
        res[ch]=dict(error=repr(e)[:300])
    json.dump(res,open(out,"w"),ensure_ascii=False,default=str)
    print(ch, res[ch].get("s"), "ERR" if "error" in res[ch] else "ok", flush=True)
