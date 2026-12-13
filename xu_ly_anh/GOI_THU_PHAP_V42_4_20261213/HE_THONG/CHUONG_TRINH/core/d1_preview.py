"""Offline actual-planner preview; never modifies an exported controller file."""
from __future__ import annotations
from datetime import datetime
import hashlib
import json
from pathlib import Path
import numpy as np
from .d1_curve import robot_curve,curve_metrics,contact_polylines,point_polyline_distance,point_polylines_min_distance


def curve_data(curve):
    """XYZ/RPY/time from FK; full orientation retained, not inferred from axis."""
    if not curve or not curve.get('status','').startswith(('V21_OFFLINE','FALLBACK_OFFLINE')):
        return None
    from scipy.spatial.transform import Rotation
    import warnings
    with warnings.catch_warnings():
        warnings.simplefilter('ignore',UserWarning)
        rpy=Rotation.from_matrix(curve['R']).as_euler('xyz',degrees=True)
    rpy=np.degrees(np.unwrap(np.radians(rpy),axis=0))
    t=np.asarray(curve['firmware_t_s']);t=t-t[0]
    return np.c_[curve['xyz'],rpy,t]


def preview(data,cfg,folder=None,n_per_knot=20,ref_dense=None):
    """Audit in worker/export stage, never during initial GUI startup.
    V30 B2: runs robot_curve on `data` (the EXACT exported Excel rows when available) so simulation and B1
    use the IDENTICAL v2_1 knots, quintic joint spline, and timing; compares against `ref_dense` (if provided)."""
    step=float(cfg.get('d1_step_mm',2.0))
    if cfg.get('d1_curve_preview',True) is False:
        return None,dict(status='NOT_ASSESSED_PREVIEW_DISABLED',step_mm=step)
    npk=max(int(n_per_knot),2)
    from .v21_plan import resolve_planner_dir, planner_name
    pdir = resolve_planner_dir(cfg)
    pname = planner_name(pdir)
    ref_arr = np.asarray(ref_dense, float) if ref_dense is not None else np.asarray(data, float)
    curve=robot_curve(data,step=step,n_per_knot=npk,v21_dir=pdir,
                      speed_scale=float(cfg.get('v22_speed_scale',1.0)),
                      uniform=bool(cfg.get('_force_uniform_timing',False)),
                      firmware_max_segments=int(cfg.get('firmware_max_segments',30000)),
                      tach_file_theo_su_kien=bool(cfg.get('tach_file_theo_su_kien',False)))
    report=curve_metrics(curve,ref_arr,float(cfg.get('paper_z_robot_mm',0.)))
    report.update(prediction_status=curve['status'],step_mm=step,model_status='OFFLINE_PROVISIONAL_NOT_PHYSICAL',
                  planner_name=curve.get('planner_name',pname),timing_mode=curve.get('timing_mode'),
                  input_array_sha256=hashlib.sha256(np.asarray(data,dtype='<f8').tobytes()).hexdigest(),
                  provenance=curve.get('provenance'))
    if 'xyz' in curve:
        plane=float(cfg.get('paper_z_robot_mm',0.))
        on=curve['xyz'][:,2]<plane
        cached_dist = curve.pop('_cached_xyz_on_dist', None)
        if cached_dist is not None and len(cached_dist) == int(on.sum()):
            distances = cached_dist
        else:
            distances = point_polylines_min_distance(curve['xyz'][on], contact_polylines(ref_arr, plane))
        deviations=np.full(len(on),np.nan);deviations[on]=distances
        curve['deviation_mm']=deviations
        report['intervals_gt_03_mm']=int(len(np.unique(np.flatnonzero(deviations>.3)//npk)))
        # A centre-line deviation matters relative to the brush footprint: 0.7 mm inside a 25 mm wide deep-press
        # blob changes nothing, the same 0.7 mm at a 4 mm wide light touch (landing/lift) is visible.
        # 'review' = deviation > 0.3 mm AND > 10 % of the footprint half-width (PROVISIONAL width model).
        from .expressive_path import width_from_press
        press=np.clip(plane-curve['xyz'][:,2],0,None)
        half=np.full(len(on),np.nan);half[on]=width_from_press(press[on])/2.
        rel=deviations/half
        curve['deviation_rel']=rel
        review=on&(deviations>.3)&(rel>.1)
        idx=np.flatnonzero(review)
        report['review_points']=int(review.sum())
        report['review_intervals']=int(len(np.unique(idx//npk)))
        report['deviation_rel_max']=float(np.nanmax(rel)) if on.any() else None
        report['review_light_touch_share']=float(np.mean(press[idx]<5.)) if len(idx) else None
        report['overshoot_status']='NOT_CLASSIFIED_REQUIRES_INK_AND_VIDEO_REVIEW'
        if report.get('xyz') is None:
            report['acceptance_status']='NO_PAPER_CONTACT'
        elif curve['status'].startswith('FALLBACK'):
            report['acceptance_status']='FALLBACK_NOT_VERIFIED_NATIVE'
        else:
            report['acceptance_status']=('PASS_NUMERICAL_TCP_ONLY' if report['xyz']['p95_mm']<=.1 and report['xyz']['max_mm']<=.2
                                         else 'PASS_RELATIVE_TO_FOOTPRINT' if report['review_points']==0 else 'REVIEW_REQUIRED')
        # Never equate a TCP threshold with ink coverage or physical calibration.
        report['ink_acceptance']='NOT_ASSESSED_BY_THIS_PREVIEW'
    else:report['acceptance_status']='NOT_ASSESSED'
    if folder:
        dest=Path(folder)/('d1_curve_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));dest.mkdir(parents=True,exist_ok=False)
        if 'xyz' in curve:
            np.savez_compressed(dest/'curve.npz',xyz=curve['xyz'],axis=curve['axis'],R=curve['R'],
                                ideal_xyz=curve['ideal_xyz'],ideal_axis=curve['ideal_axis'],
                                t_s=curve['firmware_t_s'],knot_xyz=curve['knots']['P'],
                                target_excel=np.asarray(data),q_knots_rad=curve['q_knots_rad'])
        (dest/'manifest.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
        report['artifact_dir']=str(dest)
    return curve,report


def reading_trajectory(curve,transform,z_offset=0.0):
    if curve_data(curve) is None:return None
    R=np.asarray(transform['R']);t=np.asarray(transform['t_mm']).copy()
    # z_offset moves the tool, never the paper; curve XYZ already contains it.
    ts=np.asarray(curve['firmware_t_s']);ts=ts-ts[0]
    return dict(P=(np.asarray(curve['xyz'])-t)@R,A=np.asarray(curve['axis'])@R,t=ts,
                curve_source=('FALLBACK_FROZEN_FK_LSPB_OFFLINE_PROVISIONAL' if curve['status'].startswith('FALLBACK') else 'FK_V21_FIRMWARE_LSPB_OFFLINE_PROVISIONAL'))


def composed_preview(data,parts,cfg,folder,transform,dense_parts=None,ref_dense=None):
    """Use runnable parts when the complete global plan exceeds protocol limits.
    V30 B2: runs robot_curve on `data` (the EXACT exported Excel rows) with n_per_knot=20 so simulation
    and B1 accuracy audit share the IDENTICAL v2_1 spline and FK curve (diff = 0.000000).

    Concatenated preview time is writing phases only. Home return/approach
    between files is excluded and labeled, not presented as a physical cycle.
    """
    npk = 20
    if not parts:
        curve, report = preview(data, cfg, folder, n_per_knot=npk, ref_dense=ref_dense)
        if curve_data(curve) is not None:
            return reading_trajectory(curve, transform, float(cfg.get('z_offset_mm', 0.))), curve, report
        return None, curve, report
    curve = None
    from openpyxl import load_workbook
    trajectories=[];curves=[];reports=[];offset=0.
    for part in parts:
        p=Path(folder)/part['file'];wb=load_workbook(p,read_only=True,data_only=True)
        rows=list(wb.active.iter_rows(values_only=True));wb.close()
        a_ex=np.asarray([r[:7] for r in rows[1:] if r[0] is not None],float)
        ref_p = np.asarray(dense_parts[part['file']], float) if (dense_parts and part['file'] in dense_parts) else a_ex
        part_cfg = dict(cfg, d1_step_mm=float(part.get('step_mm', cfg.get('d1_step_mm', 3.0))))
        c,rep=preview(a_ex,part_cfg,folder,n_per_knot=20,ref_dense=ref_p);reports.append(rep)
        tr=reading_trajectory(c,transform,float(cfg.get('z_offset_mm',0.)))
        if tr is None:return None,curve,dict(status='PART_PREVIEW_FAILED',parts=reports,step_mm=cfg.get('d1_step_mm',2.))
        tr['t']=tr['t']+offset;offset=float(tr['t'][-1])+1e-6
        trajectories.append(tr);curves.append(c)
    merged={k:np.concatenate([tr[k] for tr in trajectories]) for k in ('P','A','t')}
    fallback=any(c['status'].startswith('FALLBACK') for c in curves)
    merged['curve_source']=('FALLBACK_' if fallback else '')+'FK_SPLIT_WRITING_PHASES_ONLY_EXCLUDES_HOME_MOVES'
    breaks=np.cumsum([len(tr['t']) for tr in trajectories])[:-1].astype(int)
    merged['break_indices']=breaks
    combined=dict(status=('FALLBACK_OFFLINE' if fallback else 'V21_OFFLINE')+'_SPLIT_WRITING_PHASES_NOT_PHYSICAL',
                  xyz=np.concatenate([c['xyz'] for c in curves]),axis=np.concatenate([c['axis'] for c in curves]),
                  R=np.concatenate([c['R'] for c in curves]),firmware_t_s=merged['t'],break_indices=breaks,
                  deviation_mm=np.concatenate([c['deviation_mm'] for c in curves]),
                  knots=dict(P=np.concatenate([c['knots']['P'] for c in curves]),RPY=np.concatenate([c['knots']['RPY'] for c in curves])))
    finite=[r['xyz']['max_mm'] for r in reports if r.get('xyz') and r['xyz'].get('max_mm') is not None]
    summary=dict(status='SPLIT_WRITING_PHASES_ONLY_EXCLUDES_HOME_MOVES',parts=reports,step_mm=cfg.get('d1_step_mm',2.),
                 prediction_source='FALLBACK' if fallback else 'V21_READ_ONLY',
                 planner_name=reports[0].get('planner_name','v2_1') if reports else 'v2_1',
                 intervals_gt_03_mm=sum(r.get('intervals_gt_03_mm',0) for r in reports),
                 review_intervals=sum(r.get('review_intervals',0) for r in reports),
                 xyz=dict(max_mm=max(finite)) if finite else None,acceptance_status='REVIEW_REQUIRED' if finite else 'NO_PAPER_CONTACT')
    return merged,combined,summary


def summary_line(report):
    report=report or {};step=report.get('step_mm',2.)
    pname=report.get('planner_name','v2_1')
    xyz=report.get('xyz') or {}
    maximum=xyz.get('max_mm')
    value=f'{maximum:.3f} mm' if maximum is not None else 'chưa đo'
    if report.get('parts'):value+=' (các pha viết; không gồm từ/về gốc)'
    if str(report.get('prediction_source','')).startswith('FALLBACK') or str(report.get('prediction_status','')).startswith('FALLBACK'):value+=' FALLBACK'
    rv=report.get('review_intervals')
    rv_txt='chưa đo' if rv is None else (f'{rv} (chủ yếu lúc hạ/nhấc bút nhẹ)' if (report.get('review_light_touch_share') or 0)>=.5 else str(rv))
    return (f"Nội suy qua nút {step:g} mm (đường robot thật {pname}): lệch max {value} · chỗ cần xem (lệch >0,3 mm và >10% nửa vết bút): {rv_txt} · "
            f"{report.get('acceptance_status','CHƯA KIỂM')} · đặt Khoảng cách d1 = {step:g} mm trong {pname}.")
