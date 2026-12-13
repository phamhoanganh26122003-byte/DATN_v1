"""Offline robot-brush compression/width calibration; no hardware commands.

Compression in mm is not force in Newtons. No measured model is produced from
the planned six depths until corresponding real rectified ink masks are supplied.
"""
from __future__ import annotations
import hashlib
from pathlib import Path
import numpy as np

DEPTHS_MM=(2.,5.,8.,12.,16.,20.)

def calibration_plan():
    return dict(status='PLANNED_NOT_MEASURED',hardware_control=False,
        coordinate_frame='PAPER_FRAME',units='mm',
        lines=[dict(compression_mm=z,start_xy_mm=[60.,35.+30*i],end_xy_mm=[140.,35.+30*i],
                    speed_mm_s=10.,measured_width_mm=None) for i,z in enumerate(DEPTHS_MM)],
        requires=['Measured zero-contact reference','Confirmed paper-to-robot and TCP transforms',
                  'Joint/velocity/acceleration feasibility checks','Real top-down image and measured pixel scale'],
        note='Proposed paper-space test chart only; not a robot-ready Cartesian or joint command')

def measure_strip(mask_path, pixels_per_mm, roi):
    from .unicode_png import read_gray
    path=Path(mask_path)
    ppm=float(pixels_per_mm)
    if not np.isfinite(ppm) or ppm<=0:raise ValueError('Measured pixels_per_mm must be positive')
    image=read_gray(path)
    x0,y0,x1,y1=map(int,roi)
    if not (0<=x0<x1<=image.shape[1] and 0<=y0<y1<=image.shape[0]):raise ValueError('ROI outside mask')
    strip=image[y0:y1,x0:x1]>127
    widths=[]
    # Central 60% removes landing/lift blobs; measure largest contiguous run
    # in each column rather than summing unrelated specks or crossed strokes.
    for column in strip[:,int(.2*strip.shape[1]):max(int(.8*strip.shape[1]),1)].T:
        edges=np.diff(np.r_[False,column,False].astype(int))
        starts=np.flatnonzero(edges==1);ends=np.flatnonzero(edges==-1)
        if len(starts):widths.append(float(np.max(ends-starts))/ppm)
    if len(widths)<5:raise ValueError('Insufficient visible straight stroke columns')
    return dict(width_median_mm=float(np.median(widths)),width_p10_mm=float(np.percentile(widths,10)),
                width_p90_mm=float(np.percentile(widths,90)),columns=len(widths),
                source=str(path.resolve()),sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                pixels_per_mm=ppm,roi=list(roi),status='MEASURED_MASK_WIDTH_SCALE_USER_SUPPLIED')

def compare_against_provisional(press_mm, fitted_width_mm, measured_width_mm):
    """Compare a newly fitted robot-brush model against the provisional human-brush PRESS_WIDTH_MODEL
    on the exact measured calibration strips; acceptance requires strictly lower MAE."""
    from .expressive_path import PRESS_WIDTH_MODEL
    x = np.asarray(press_mm, float)
    y_meas = np.asarray(measured_width_mm, float)
    y_new = np.asarray(fitted_width_mm, float)
    y_old = np.interp(x, PRESS_WIDTH_MODEL['press_mm'], PRESS_WIDTH_MODEL['width_mm'])
    mae_new = float(np.mean(np.abs(y_new - y_meas)))
    mae_old = float(np.mean(np.abs(y_old - y_meas)))
    improved = bool(mae_new < mae_old)
    return dict(new_mae_mm=round(mae_new, 4), provisional_mae_mm=round(mae_old, 4),
                mae_improvement_mm=round(mae_old - mae_new, 4),
                better_than_provisional=improved,
                gate_status='PASS_BETTER_THAN_PROVISIONAL' if improved else 'FAIL_NOT_BETTER_THAN_PROVISIONAL')


def fit_compression_width(observations, brush_id):
    if not brush_id:raise ValueError('Real brush identifier is required')
    ordered=sorted(observations,key=lambda r:float(r['compression_mm']))
    x=np.array([r['compression_mm'] for r in ordered],float)
    y=np.array([r['width_median_mm'] for r in ordered],float)
    if len(x)<6 or not np.isfinite(x).all() or not np.isfinite(y).all() or np.any(np.diff(x)<=0) or np.any(y<=0):
        raise ValueError('Need six distinct finite measured depth/width pairs')
    if any(not r.get('sha256') or not r.get('source') for r in ordered):raise ValueError('Every observation needs image provenance')
    blocks=[]
    for i,value in enumerate(y):
        blocks.append([i,i,float(value),1])
        while len(blocks)>1 and blocks[-2][2]/blocks[-2][3]>blocks[-1][2]/blocks[-1][3]:
            b=blocks.pop();a=blocks.pop();blocks.append([a[0],b[1],a[2]+b[2],a[3]+b[3]])
    fitted=np.empty_like(y)
    for start,end,total,count in blocks:fitted[start:end+1]=total/count
    comparison=compare_against_provisional(x,fitted,y)
    return dict(status='PROVISIONAL_ROBOT_BRUSH_MEASURED_NOT_DEPLOYED',brush_id=brush_id,
                model_kind='COMPRESSION_MM_TO_WIDTH_MM_NOT_FORCE_NEWTONS',press_mm=x.tolist(),
                width_mm=fitted.tolist(),observations=ordered,
                comparison_vs_provisional=comparison,
                automatic_product_replacement=False)
