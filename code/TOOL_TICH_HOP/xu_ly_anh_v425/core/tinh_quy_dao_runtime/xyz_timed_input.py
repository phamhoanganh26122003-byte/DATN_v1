"""Strict XYZ(+time) import. Timed samples preserve dwell, order and original timing."""
from pathlib import Path
import csv
import numpy as np

class TrajectoryInputError(ValueError):
    pass

def inspect_samples(points, times=None):
    p=np.asarray(points,float)
    if p.ndim!=2 or p.shape[1]!=3 or len(p)<2:
        raise TrajectoryInputError('Cần ít nhất 2 mẫu XYZ.')
    if not np.isfinite(p).all():
        bad=np.flatnonzero(~np.isfinite(p).all(axis=1))+1
        raise TrajectoryInputError('Thiếu XYZ ở mẫu '+', '.join(map(str,bad[:10]))+'. Không nối qua đoạn mất Z.')
    distance=np.linalg.norm(np.diff(p,axis=0),axis=1)
    result={'samples':len(p),'stationary_pairs':int(np.sum(distance<1e-6))}
    if times is not None:
        t=np.asarray(times,float)
        if t.shape!=(len(p),) or not np.isfinite(t).all() or np.any(np.diff(t)<=0):
            raise TrajectoryInputError('Thời gian phải hữu hạn, đủ từng mẫu và tăng nghiêm ngặt.')
        result.update(duration_s=float(t[-1]-t[0]),stationary_interval_s=float(np.diff(t)[distance<1e-6].sum()))
    return result

def read_trajectory(path):
    path=Path(path)
    if path.suffix.lower()=='.csv':
        with path.open(encoding='utf-8-sig',newline='') as stream: data=list(csv.reader(stream))
    else:
        from openpyxl import load_workbook
        wb=load_workbook(path,read_only=True,data_only=True)
        try: data=list(wb.active.values)
        finally: wb.close()
    data=[(i,list(r)) for i,r in enumerate(data,1) if any(v is not None and str(v).strip() for v in r)]
    if not data: raise TrajectoryInputError('Tệp rỗng.')
    def number(v):
        if isinstance(v,bool) or v is None or str(v).strip()=='':raise ValueError()
        n=float(str(v).strip().replace(',','.'))
        if not np.isfinite(n):raise ValueError()
        return n
    header=[str(v).strip().lower() for v in data[0][1]]
    def column(names):return next((header.index(n) for n in names if n in header),None)
    xyzcols=[column(names) for names in [('x_mm','x (mm)','x'),('y_mm','y (mm)','y'),('z_mm','z (mm)','z')]]
    timecol=column(('time_s','t (s)','t_s','t','time (s)'))
    named=all(c is not None for c in xyzcols)
    if named:data=data[1:]
    else:
        xyzcols=[0,1,2];timecol=None
        try: [number(v) for v in data[0][1][:3]]
        except (ValueError,TypeError):
            raise TrajectoryInputError('Không nhận ra cột XYZ. Cần X_mm, Y_mm, Z_mm và time_s cho dữ liệu video.')
    eventcol=column(('event',)) if named else None
    synccol=column(('sync_quality',)) if named else None
    unresolved=[lineno for lineno,row in data if
                (eventcol is not None and len(row)>eventcol and row[eventcol]=='UNRESOLVED_TRANSFER') or
                (synccol is not None and len(row)>synccol and row[synccol]=='STROKE_VIDEO_MISMATCH')]
    if unresolved:
        raise TrajectoryInputError('Z có thể đã đầy đủ nhưng chưa ghép khớp nét XY với video. Không đưa đường nối chưa xác nhận vào quỹ đạo điều khiển; kiểm tra ghép nét trong tool XYZ.')
    points=[];times=[];bad=[]
    for lineno,row in data:
        try:
            points.append([number(row[k]) for k in xyzcols])
            if timecol is not None:times.append(number(row[timecol]))
        except (ValueError,TypeError,IndexError):bad.append(lineno)
    if bad:raise TrajectoryInputError('Hàng thiếu/sai XYZ hoặc thời gian: '+', '.join(map(str,bad[:12]))+'. Dừng nhập; không bỏ hàng rồi nối qua đoạn mất dấu.')
    p=np.asarray(points,float);t=np.asarray(times,float) if timecol is not None else None
    info=inspect_samples(p,t)
    info.update(mode='XYZ_TIME_LOCKED' if t is not None else 'GEOMETRY_ONLY',source=str(path),time_origin_s=float(t[0]) if t is not None else None)
    if t is not None:t=t-t[0]
    return p,t,info

def consecutive_geometry(points,tolerance=1e-6):
    p=np.asarray(points,float);inspect_samples(p)
    keep=[0]
    for i in range(1,len(p)):
        if np.linalg.norm(p[i]-p[keep[-1]])>=tolerance:keep.append(i)
    return p[keep],keep
