"""Video-independent pose tool: native PTS, causal preview, audited offline refinement.

No camera/hardware control. All configurations and algorithms live in this workspace.
"""
from __future__ import annotations
import argparse
import csv
import ctypes
from datetime import datetime
from fractions import Fraction
import json
import math
from pathlib import Path
import queue
import shutil
import threading
import time
import uuid
try:
    from ..dung_chung.tzvn import TZ_VN as _TZ_VN_SAFE
except ImportError:                     # module loaded outside the core package
    from tzvn import TZ_VN as _TZ_VN_SAFE  # type: ignore
import av
import cv2
import numpy as np
from .video_loader import VideoLoader, DecodeFailure, sha256_file
from .geometry_configuration import validate_geometry_configuration
from .causal24 import CausalStreamingPoseProcessor
from . import polyhedral24 as pm
from . import temporal24 as opt
from ..dung_chung.xlsx_export import export_run_to_xlsx
from . import layout_selfcal as ls
from . import depth_prior as dprior

ROOT=Path(__file__).resolve().parents[2]
TOOL=ROOT
cv2.setNumThreads(1)
VALID_POSES={'DIRECT_MULTI_MARKER','DIRECT_SINGLE_MARKER','OPTICAL_FLOW_PNP'}

def strict_json(value):
    if isinstance(value,dict):return {str(k):strict_json(v) for k,v in value.items()}
    if isinstance(value,(list,tuple)):return [strict_json(v) for v in value]
    if isinstance(value,np.ndarray):return strict_json(value.tolist())
    if isinstance(value,(float,np.floating)):return float(value) if math.isfinite(value) else None
    if isinstance(value,np.integer):return int(value)
    return value

def save_json(path,value):
    path.write_text(json.dumps(strict_json(value),ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')

def save_jsonl(path,rows):
    with path.open('w',encoding='utf-8') as f:
        for r in rows:
            f.write(json.dumps(strict_json(r),ensure_ascii=False,allow_nan=False)+'\n')

def save_csv(path,rows):
    empty_schemas={
        'aruco_detections.csv':['frame_id','pts','time_base','timestamp_s','marker_id','source','direct','used_in_pnp','bit_errors','contrast','border_black_fraction','fb_error_px','anchor_frame_id','tracking_age'],
        'aruco_corners.csv':['frame_id','pts','time_base','marker_id','source','direct','corner_index','x_px','y_px'],
        'master_frame_timeline.csv':['frame_id','timestamp_s','pts','time_base','timestamp_source','decode_status','error'],
        'frame_quality_metrics.csv':['frame_id','pts','time_base','timestamp_s','brightness','contrast','laplacian_variance','direct_marker_count','quality_policy'],
        'dual_hypotheses.csv':['frame_id','timestamp_s','mode','marker_id','pose_status','branch_0_reproj_px','branch_0_z_mm','branch_0_rot_prev_deg','branch_0_rot_next_deg','branch_0_score','branch_0_kin_ok','branch_1_reproj_px','branch_1_z_mm','branch_1_rot_prev_deg','branch_1_rot_next_deg','branch_1_score','branch_1_kin_ok','sep_deg','score_margin','selected_branch','ambiguous','reason'],
        'realtime_full_ledger.csv':['frame_id','pts','time_base','timestamp_s','processed','pose_status','trajectory_status','trust_tier','has_numerical_pose','accepted_intrinsic','measurement_source','coordinate_frame','x_mm','y_mm','z_mm','roll_deg','pitch_deg','yaw_deg','qx','qy','qz','qw','t_enqueued_mono_s','t_result_ready_mono_s','timestamp_origin'],
    }
    keys=list(dict.fromkeys(k for r in rows for k in r)) if rows else empty_schemas.get(path.name,['frame_id','pts','time_base','timestamp_s','x_mm','y_mm','z_mm','roll_deg','pitch_deg','yaw_deg','qx','qy','qz','qw','pose_status','trajectory_status'])
    with path.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=keys);w.writeheader();w.writerows(rows)

def prepare_calibration(path,wh,target):
    d=json.loads(Path(path).read_text('utf-8-sig'))
    size=d.get('image_size',d.get('image_size_wh'))
    if not size or len(size)!=2:raise ValueError('Calibration must declare image_size [width,height]')
    K=np.asarray(d['camera_matrix'],float);dist=np.asarray(d['dist_coeffs'],float)
    if K.shape!=(3,3) or not np.isfinite(K).all() or not np.isfinite(dist).all() or min(K[0,0],K[1,1])<=0:
        raise ValueError('Invalid calibration coefficients')
    w,h=wh;cw,ch=map(int,size)
    if min(w,h,cw,ch)<=0 or abs(w/h-cw/ch)>1e-6:
        raise ValueError('Aspect ratio differs from calibration. Supply calibration for the actual camera crop.')
    K[0,:]*=w/cw;K[1,:]*=h/ch
    d.update(camera_matrix=K.tolist(),image_size=[w,h],original_image_size=[cw,ch],
             calibration_status='PROVISIONAL_CALIBRATION',
             resolution_policy='NATIVE_MATCH' if [w,h]==[cw,ch] else 'SCALED_INTRINSICS_SAME_ASPECT_UNVERIFIED_LENS')
    save_json(target,d);return d

def snapshot_reported_camera_setup(cfg):
    path=TOOL/'configs/camera_setup.json'
    if not path.is_file():return None
    setup=json.loads(path.read_text('utf-8-sig'))
    shutil.copyfile(path,cfg/'camera_setup_reported.json')
    # Documentation only. Manual setup values are never silently applied as
    # calibrated camera-to-world/robot extrinsics by this pipeline.
    return dict(reported=setup,source_sha256=sha256_file(cfg/'camera_setup_reported.json'),
                applied_to_pose=False,output_coordinate_frame='CAMERA_FRAME')

def export_pose(row,T,reference,tcp,tip,prev_eul_cam=None,prev_eul_rel=None,prev_q_rel=None):
    r=dict(row)
    if T is None:return r
    R=T[:3,:3];p=T[:3,3];q=pm.rotation_matrix_to_quaternion(R)
    if math.isfinite(float(row.get('qw',math.nan))):
        old=np.array([row[k] for k in ('qx','qy','qz','qw')],float)
        if np.dot(q,old)<0:q=-q
    r.update(zip(('x_mm','y_mm','z_mm'),map(float,p)))
    r.update(zip(('qx','qy','qz','qw'),map(float,q)))
    r.update(zip(('roll_deg','pitch_deg','yaw_deg'),pm.rot_to_zyx_euler_deg(R,prev_eul_cam)[:3]))
    for label,offset in [('tcp',tcp),('tip',tip)]:
        r.update(zip((f'{label}_{a}_cam_mm' for a in 'xyz'),map(float,R@offset+p)))
    if reference is not None:
        Tr=np.linalg.inv(reference)@T;qr=pm.rotation_matrix_to_quaternion(Tr[:3,:3])
        if prev_q_rel is not None and np.dot(qr,prev_q_rel)<0:qr=-qr
        r.update(zip(('x_rel_mm','y_rel_mm','z_rel_mm'),map(float,Tr[:3,3])))
        r.update(zip(('qx_rel','qy_rel','qz_rel','qw_rel'),map(float,qr)))
        r.update(zip(('roll_rel_deg','pitch_rel_deg','yaw_rel_deg'),pm.rot_to_zyx_euler_deg(Tr[:3,:3],prev_eul_rel)[:3]))
        for label,offset in [('tcp',tcp),('tip',tip)]:
            r.update(zip((f'{label}_{a}_rel_mm' for a in 'xyz'),map(float,Tr[:3,:3]@offset+Tr[:3,3])))
    return r

def _cached_pattern_quality(proc,gray,c,m,direct):
    cache=getattr(proc,'last_pattern_metrics',{}) if direct else getattr(proc,'last_flow_pattern_metrics',{})
    if m in cache:return cache[m]
    return proc.pattern_val.assess(gray,c,m)

def extract_selected_obs(proc,row,used):
    used_ids={int(x) for x in str(row.get('used_marker_ids','NONE')).split(';') if x not in ('NONE','')}
    gray=proc.prev_gray;selected={}
    entries=[(m,c,True,proc.last_direct_sources.get(m,'DIRECT')) for m,c in sorted(proc.last_direct_detections.items())]
    if row['pose_status']=='OPTICAL_FLOW_PNP':entries += [(m,c,False,'OPTICAL_FLOW_PYRLK') for m,c in sorted(used.items()) if m in used_ids]
    for m,c,direct,source in entries:
        active=m in used_ids and ((direct and row['pose_status'].startswith('DIRECT_')) or (not direct and row['pose_status']=='OPTICAL_FLOW_PNP'))
        if not active:continue
        q=_cached_pattern_quality(proc,gray,c,m,direct)
        selected[m]=dict(marker_id=m,corners=c.copy(),source=source,direct=direct,used_in_pnp=True,
                         fb_error_px=row['flow_fb_error_px'] if not direct else math.nan,
                         contrast=q['contrast'],border_black_fraction=q['border_black_fraction'],bit_errors=q['bit_errors'])
    return selected

def observation_rows(proc,frame,row,used,gray_override=None,direct_dets_override=None,direct_srcs_override=None,pat_cache=None,flow_pat_cache=None,lap_subsample=1):
    fid=int(row['frame_id']);used_ids={int(x) for x in str(row.get('used_marker_ids','NONE')).split(';') if x not in ('NONE','')}
    gray=proc.prev_gray if gray_override is None else gray_override
    d_dets=proc.last_direct_detections if direct_dets_override is None else direct_dets_override
    d_srcs=proc.last_direct_sources if direct_srcs_override is None else direct_srcs_override
    p_cache=getattr(proc,'last_pattern_metrics',{}) if pat_cache is None else pat_cache
    fp_cache=getattr(proc,'last_flow_pattern_metrics',{}) if flow_pat_cache is None else flow_pat_cache
    observations=[];cs=[];selected={}
    entries=[(m,c,True,d_srcs.get(m,'DIRECT')) for m,c in sorted(d_dets.items())]
    if row['pose_status']=='OPTICAL_FLOW_PNP':entries += [(m,c,False,'OPTICAL_FLOW_PYRLK') for m,c in sorted(used.items()) if m in used_ids]
    for m,c,direct,source in entries:
        q=(p_cache[m] if (direct and m in p_cache) else (fp_cache[m] if (not direct and m in fp_cache) else proc.pattern_val.assess(gray,c,m)))
        active=m in used_ids and ((direct and row['pose_status'].startswith('DIRECT_')) or (not direct and row['pose_status']=='OPTICAL_FLOW_PNP'))
        meta=dict(marker_id=m,corners=c.copy(),source=source,direct=direct,used_in_pnp=active,
                  fb_error_px=row['flow_fb_error_px'] if not direct else math.nan,
                  contrast=q['contrast'],border_black_fraction=q['border_black_fraction'],bit_errors=q['bit_errors'])
        if active:selected[m]=meta
        observations.append(dict(frame_id=fid,pts=row['pts'],time_base=row['time_base'],timestamp_s=row['timestamp_s'],
                                 marker_id=m,source=source,direct=direct,used_in_pnp=active,
                                 bit_errors=q['bit_errors'],contrast=q['contrast'],border_black_fraction=q['border_black_fraction'],
                                 fb_error_px=meta['fb_error_px'],anchor_frame_id=row['anchor_frame_id'] if not direct else fid,
                                 tracking_age=row['tracking_age'] if not direct else 0))
        cs.extend(dict(frame_id=fid,pts=row['pts'],time_base=row['time_base'],marker_id=m,source=source,direct=direct,
                       corner_index=i,x_px=float(c[i,0]),y_px=float(c[i,1])) for i in range(4))
    g_lap=gray if lap_subsample<=1 else gray[::lap_subsample,::lap_subsample]
    lap_type=cv2.CV_64F if lap_subsample<=1 else cv2.CV_32F
    qpol='DIAGNOSTIC_ONLY_NO_FRAME_REMOVAL' if lap_subsample<=1 else f'DIAGNOSTIC_ONLY_ASYNC_SUBSAMPLE_{lap_subsample}X_CV32F'
    quality=dict(frame_id=fid,pts=row['pts'],time_base=row['time_base'],timestamp_s=row['timestamp_s'],
                 brightness=float(g_lap.mean()),contrast=float(g_lap.std()),laplacian_variance=float(cv2.Laplacian(g_lap,lap_type).var()),
                 direct_marker_count=len(d_dets),quality_policy=qpol)
    return observations,cs,selected,quality

def fast_fisher_sigma_z_mm(T_cam,used_obs,solver,K,dist):
    if T_cam is None or not used_obs:return math.nan
    mids=sorted(used_obs)
    obj=np.vstack([solver.corners3d_body[m] for m in mids]).astype(np.float64)
    _,J_se3=opt.project_jacobian_se3_left(obj,T_cam,K,dist)
    sigma_px=1.5
    H=(J_se3.T@J_se3)/(sigma_px*sigma_px)+1e-9*np.eye(6)
    try:
        cov=np.linalg.inv(H)
        vz=float(cov[5,5])
        return math.sqrt(vz) if vz>=0.0 and math.isfinite(vz) else math.nan
    except np.linalg.LinAlgError:
        return math.nan

def classify_trust_tier(pose_status,used_obs,T,reproj_px,fisher_sigma_z_mm,dual_score_margin=math.nan,
                        review_status='',forensic_verdict='',delta_xyz_mm=0.0,delta_rot_deg=0.0,processed=True):
    """Separate numerical pose availability vs intrinsic acceptance vs review/ambiguous vs lost/not-processed."""
    if not processed or pose_status=='NOT_PROCESSED':
        return dict(trust_tier='LOST_OR_NOT_PROCESSED',has_numerical_pose=False,accepted_intrinsic=False,review_required=False,trust_reason='NOT_PROCESSED_LOW_LATENCY_SKIP')
    if pose_status=='SINGLE_MARKER_AMBIGUOUS':
        return dict(trust_tier='REVIEW_REQUIRED_OR_AMBIGUOUS',has_numerical_pose=False,accepted_intrinsic=False,review_required=True,trust_reason='SINGLE_MARKER_AMBIGUOUS')
    if T is None or pose_status not in VALID_POSES:
        return dict(trust_tier='LOST_OR_NOT_PROCESSED',has_numerical_pose=False,accepted_intrinsic=False,review_required=False,trust_reason='TRACKING_LOST')
    reasons=[]
    n_obs=len(used_obs) if used_obs else 0
    rep=float(reproj_px) if reproj_px is not None else math.nan
    sz=float(fisher_sigma_z_mm) if fisher_sigma_z_mm is not None else math.nan
    mar=float(dual_score_margin) if str(dual_score_margin) not in ('','nan','None') else math.nan
    if n_obs==1 and pose_status=='OPTICAL_FLOW_PNP':reasons.append('SINGLE_MARKER_OPTICAL_FLOW')
    if not math.isfinite(rep) or rep>(4.0 if n_obs<=1 else 5.5):reasons.append('HIGH_REPROJ')
    if not math.isfinite(sz) or sz>15.0:reasons.append('HIGH_FISHER_SIGMA_Z')
    if math.isfinite(mar) and mar<2.0:reasons.append('LOW_DUAL_MARGIN')
    if str(review_status)=='REVIEW_REQUIRED' or 'UNRESOLVED' in str(forensic_verdict):reasons.append('FORENSIC_REVIEW_FLAG')
    if math.isfinite(float(delta_xyz_mm)) and float(delta_xyz_mm)>10.0:reasons.append('LARGE_OPT_SHIFT_XYZ')
    if math.isfinite(float(delta_rot_deg)) and float(delta_rot_deg)>5.0:reasons.append('LARGE_OPT_SHIFT_ROT')
    if reasons:
        return dict(trust_tier='REVIEW_REQUIRED_OR_AMBIGUOUS',has_numerical_pose=True,accepted_intrinsic=False,review_required=True,trust_reason='|'.join(reasons))
    return dict(trust_tier='ACCEPTED_INTRINSIC',has_numerical_pose=True,accepted_intrinsic=True,review_required=False,trust_reason='ACCEPTED_INTRINSIC')

def build_not_processed_row(tl_row,t_enq,t_drop,ref_fid=None):
    nan_keys=('x_mm','y_mm','z_mm','roll_deg','pitch_deg','yaw_deg','qx','qy','qz','qw',
              'x_rel_mm','y_rel_mm','z_rel_mm','roll_rel_deg','pitch_rel_deg','yaw_rel_deg','qx_rel','qy_rel','qz_rel','qw_rel',
              'tcp_x_cam_mm','tcp_y_cam_mm','tcp_z_cam_mm','tip_x_cam_mm','tip_y_cam_mm','tip_z_cam_mm',
              'tcp_x_rel_mm','tcp_y_rel_mm','tcp_z_rel_mm','tip_x_rel_mm','tip_y_rel_mm','tip_z_rel_mm',
              'reprojection_error_px','flow_fb_error_px','dual_score_margin','fisher_sigma_z_mm')
    out={
        'frame_id':int(tl_row['frame_id']),'pts':tl_row['pts'],'time_base':tl_row['time_base'],
        'timestamp_s':float(tl_row['timestamp_s']) if tl_row['timestamp_s'] is not None else math.nan,
        'timestamp_source':tl_row['timestamp_source'],'decode_status':tl_row['decode_status'],
        'processed':False,'pose_status':'NOT_PROCESSED','trajectory_status':'NOT_PROCESSED',
        'trust_tier':'LOST_OR_NOT_PROCESSED','has_numerical_pose':False,'accepted_intrinsic':False,'review_required':False,
        'trust_reason':'NOT_PROCESSED_LOW_LATENCY_SKIP','measurement_source':'NONE','used_marker_ids':'NONE',
        'coordinate_frame':'CAMERA_FRAME','timestamp_origin':'SIMULATED_VIDEO_QUEUE_PUBLISH_TIME',
        't_enqueued_mono_s':round(float(t_enq),6) if math.isfinite(t_enq) else math.nan,
        't_result_ready_mono_s':round(float(t_drop),6) if math.isfinite(t_drop) else math.nan,
        'review_status':'NOT_PROCESSED','confidence_policy':'UN_CALIBRATED_HEURISTIC_SCORE_NOT_ACCURACY_PROBABILITY',
    }
    for k in nan_keys:out[k]=math.nan
    # Explicit (also when empty): JSONL rows without the key fell back to the manifest reference while the
    # CSV wrote '', so every NOT_PROCESSED row failed the Excel parity check and realtime runs were never
    # accepted for simulation (fix 2026-12-03).
    fid=int(tl_row['frame_id'])
    out['reference_frame_id']=int(ref_fid) if (ref_fid is not None and fid>=int(ref_fid)) else ''
    return out

def dual_hypothesis_record(fid,timestamp_s,mode_label,pose_status,dual_info):
    if not dual_info:return None
    hyps=dual_info.get('hypotheses') or []
    def _h(i,key):
        return hyps[i].get(key,math.nan) if i<len(hyps) else math.nan
    return dict(
        frame_id=int(fid),timestamp_s=round(float(timestamp_s),9),mode=mode_label,
        marker_id=int(dual_info.get('marker_id',-1)),pose_status=str(pose_status),
        branch_0_reproj_px=_h(0,'reproj_px'),branch_0_z_mm=_h(0,'z_cam_mm'),
        branch_0_rot_prev_deg=_h(0,'rot_prev_deg'),branch_0_rot_next_deg=_h(0,'rot_next_deg'),
        branch_0_score=_h(0,'score'),branch_0_kin_ok=_h(0,'kin_ok'),
        branch_1_reproj_px=_h(1,'reproj_px'),branch_1_z_mm=_h(1,'z_cam_mm'),
        branch_1_rot_prev_deg=_h(1,'rot_prev_deg'),branch_1_rot_next_deg=_h(1,'rot_next_deg'),
        branch_1_score=_h(1,'score'),branch_1_kin_ok=_h(1,'kin_ok'),
        sep_deg=round(float(dual_info.get('sep_deg',math.nan)),3) if math.isfinite(float(dual_info.get('sep_deg',math.nan))) else math.nan,
        score_margin=dual_info.get('score_margin',math.nan),
        selected_branch=dual_info.get('selected_index') if dual_info.get('selected_index') is not None else '',
        ambiguous=bool(dual_info.get('ambiguous',False)),reason=str(dual_info.get('reason','')),
    )

def refine_single_marker_offline(rows,records,single_cands,proc):
    """Offline-only (uses future multi-marker anchors within <=0.25s) dual-hypothesis IPPE pass."""
    multi_idx=[i for i,r in enumerate(rows) if r['pose_status']=='DIRECT_MULTI_MARKER' and records[i]['T_raw_cam'] is not None]
    recovered_fids=[];downgraded_fids=[];offline_dual_rows=[]
    for i,det_map in single_cands.items():
        if len(det_map)!=1:continue
        st=rows[i]['pose_status']
        if st not in ('DIRECT_SINGLE_MARKER','SINGLE_MARKER_AMBIGUOUS'):continue
        mid=next(iter(det_map));t_s=float(rows[i]['timestamp_s'])
        prev_i=max((j for j in multi_idx if j<i and 0<t_s-float(rows[j]['timestamp_s'])<=0.25),default=None)
        next_i=min((j for j in multi_idx if j>i and 0<float(rows[j]['timestamp_s'])-t_s<=0.25),default=None)
        if prev_i is None and next_i is None:continue
        pT=records[prev_i]['T_raw_cam'] if prev_i is not None else None;pt=float(rows[prev_i]['timestamp_s']) if prev_i is not None else None
        nT=records[next_i]['T_raw_cam'] if next_i is not None else None;nt=float(rows[next_i]['timestamp_s']) if next_i is not None else None
        ev=proc.solver.evaluate_single_marker_hypotheses(mid,det_map[mid],proc.K,proc.dist,t_s,prev_T=pT,prev_time_s=pt,next_T=nT,next_time_s=nt)
        if ev['ok']:
            ch=ev['chosen'];new_st='DIRECT_SINGLE_MARKER'
            if st=='SINGLE_MARKER_AMBIGUOUS':recovered_fids.append(int(rows[i]['frame_id']))
            records[i]['T_raw_cam']=ch['T_cb'].copy();records[i]['is_raw_observed']=True;records[i]['raw_pose_status']=new_st
            if not records[i]['used_obs']:
                src=proc.last_direct_sources.get(mid,'NATIVE_1X') if hasattr(proc,'last_direct_sources') else 'NATIVE_1X'
                records[i]['used_obs']={mid:dict(marker_id=mid,corners=det_map[mid].copy(),source=src,direct=True,used_in_pnp=True,fb_error_px=math.nan,contrast=80.,border_black_fraction=0.9)}
            rows[i]['offline_pose_status']=new_st;rows[i]['dual_selected_branch']=ev['selected_index']
            rows[i]['dual_score_margin']=ev['score_margin'];rows[i]['dual_ambiguous']=False;rows[i]['dual_reason']=ev['reason']
        else:
            new_st='SINGLE_MARKER_AMBIGUOUS'
            if st=='DIRECT_SINGLE_MARKER':downgraded_fids.append(int(rows[i]['frame_id']))
            records[i]['T_raw_cam']=None;records[i]['is_raw_observed']=False;records[i]['raw_pose_status']=new_st
            rows[i]['offline_pose_status']=new_st;rows[i]['dual_selected_branch']=''
            rows[i]['dual_score_margin']=ev.get('score_margin',math.nan);rows[i]['dual_ambiguous']=True;rows[i]['dual_reason']=ev.get('reason','')
        rec_d=dual_hypothesis_record(rows[i]['frame_id'],t_s,'OFFLINE_USES_FUTURE_FRAMES',new_st,ev)
        if rec_d:offline_dual_rows.append(rec_d)
    return offline_dual_rows,recovered_fids,downgraded_fids

def optimize_records(records,proc,cancel,progress,window=120,stage='b1'):
    """Bound dense solver memory; overlap windows, returning audited Raw/B1/B2 stages cleanly."""
    T_raw=[r['T_raw_cam'] for r in records]
    st_raw=['RAW_OBSERVED' if t is not None else 'LOST' for t in T_raw]
    if stage=='raw':
        return dict(T_selected=T_raw,status_selected=st_raw,T_b1=T_raw,st_b1=st_raw,T_b2=T_raw,st_b2=st_raw,audits=[])
    T_b1=[t.copy() if t is not None else None for t in T_raw]
    T_b2=[t.copy() if t is not None else None for t in T_raw]
    st_b1=['B1_WEIGHTED_FRAME' if t is not None else 'LOST' for t in T_raw]
    st_b2=['RAW_OBSERVED' if t is not None else 'LOST' for t in T_raw]
    audits=[]
    for seg in opt._split_continuous_segments(records,T_raw,max_dt_s=float('inf')):
        for start in range(0,len(seg),window):
            if cancel.is_set():
                return dict(
                    T_selected=T_b2 if stage=='b2' else T_b1,
                    status_selected=st_b2 if stage=='b2' else st_b1,
                    T_b1=T_b1,st_b1=st_b1,T_b2=T_b2,st_b2=st_b2,audits=audits,
                )
            core=seg[start:start+window];ids=seg[max(0,start-8):min(len(seg),start+window+8)]
            result=opt.run_audited_stages([records[i] for i in ids],proc.solver,proc.K,proc.dist)
            for gi in core:
                li=ids.index(gi)
                T_b1[gi]=result['T_b1'][li]
                st_b1[gi]='B1_WEIGHTED_FRAME' if (T_b1[gi] is not None and result['b1_audits'][li].get('opt_success')) else ('RAW_FALLBACK' if T_b1[gi] is not None else 'LOST')
                T_b2[gi]=result['T_b2'][li]
                st_b2[gi]=result['frame_b2_status'][li]
            audits.append(dict(frame_ids=[ids[0],ids[-1]],b1=result['b1_audits'],b2=result['b2_seg_audits']))
            progress(dict(kind='status',message=f'Tối ưu ({stage.upper()}) frame {core[0]}–{core[-1]}'))
    return dict(
        T_selected=T_b2 if stage=='b2' else T_b1,
        status_selected=st_b2 if stage=='b2' else st_b1,
        T_b1=T_b1,st_b1=st_b1,T_b2=T_b2,st_b2=st_b2,audits=audits,
    )

def apply_offline_single_marker_depth_map(records,Ts,statuses,proc,max_dt_s=0.30):
    """Offline MAP depth for single-face frames: prior = SE(3) interpolation of the nearest multi-face frames
    before AND after (uses future frames; accuracy mode only). Returns per-frame info dicts."""
    n=len(records);info=[None]*n
    multi=[i for i in range(n) if Ts[i] is not None and len(records[i].get('used_obs') or {})>=2]
    if not multi:return info
    import bisect
    for i in range(n):
        obs=records[i].get('used_obs') or {}
        if Ts[i] is None or len(obs)!=1:continue
        t=float(records[i]['timestamp_s']);k=bisect.bisect_left(multi,i)
        jp=multi[k-1] if k>0 else None;jn=multi[k] if k<len(multi) else None
        okp=jp is not None and t-float(records[jp]['timestamp_s'])<=max_dt_s
        okn=jn is not None and float(records[jn]['timestamp_s'])-t<=max_dt_s
        if okp and okn:
            T_prior=dprior.interpolate_se3(Ts[jp],float(records[jp]['timestamp_s']),Ts[jn],float(records[jn]['timestamp_s']),t);sig=2.5;side='BOTH'
        elif okp or okn:
            j=jp if okp else jn;T_prior=Ts[j];sig=5.0;side='PAST' if okp else 'FUTURE'
        else:continue
        m=next(iter(obs));res=dprior.map_refine_with_prior(Ts[i],proc.solver.corners3d_body[m],obs[m]['corners'],proc.K,proc.dist,T_prior,sigma_depth_mm=sig)
        if res is None:continue
        Ts[i]=res['T'];statuses[i]='B1_SINGLE_MARKER_MAP_PRIOR'
        info[i]=dict(pose_estimator=dprior.ESTIMATOR_LABEL+'_OFFLINE_'+side,depth_prior_shift_mm=round(res['depth_shift_mm'],4),
                     sigma_z_post_mm=round(res['sigma_z_post_mm'],4) if math.isfinite(res['sigma_z_post_mm']) else math.nan)
    return info

def _build_stage_rows(rows,records,Ts,statuses,ref,proc,stage_tag,policy_tag,extra=None):
    refT=next((T for r,T in zip(rows,Ts) if r['frame_id']==ref),None)
    out_rows=[]
    prev_eul_cam=None;prev_eul_rel=None;prev_q_rel=None
    for i,(r,T,st) in enumerate(zip(rows,Ts,statuses)):
        rr=export_pose(r,T,refT,proc.tcp_offset,proc.tip_offset,prev_eul_cam=prev_eul_cam,prev_eul_rel=prev_eul_rel,prev_q_rel=prev_q_rel)
        if 'offline_pose_status' in r:rr['pose_status']=r['offline_pose_status']
        if extra is not None and extra[i]:rr.update(extra[i])
        if T is not None:
            prev_eul_cam=(rr['roll_deg'],rr['pitch_deg'],rr['yaw_deg'])
            if refT is not None and math.isfinite(float(rr.get('qw_rel',math.nan))):
                prev_eul_rel=(rr['roll_rel_deg'],rr['pitch_rel_deg'],rr['yaw_rel_deg'])
                prev_q_rel=np.array([rr['qx_rel'],rr['qy_rel'],rr['qz_rel'],rr['qw_rel']],float)
        rr.update(trajectory_status=st,reference_frame_id=ref,processed=True,layout_version=getattr(proc,'layout_version',''),
                  optimization_stage=stage_tag,optimization_policy=policy_tag,
                  coordinate_frame='B0_RELATIVE' if (refT is not None and T is not None) else 'CAMERA_FRAME',
                  timestamp_origin='OFFLINE_OPTIMIZED_USES_FUTURE_FRAMES' if stage_tag!='raw' else 'OFFLINE_RAW_WITH_OFFLINE_SINGLE_REFINEMENT',
                  result_age_ms=math.nan,processing_wall_ms=math.nan,
                  t_proc_start_mono_s=math.nan,t_result_ready_mono_s=math.nan,t_enqueued_mono_s=math.nan,queue_wait_ms=math.nan)
        sig_z_opt=math.nan;dp=0.0;dr=0.0
        if T is not None:
            old=records[i]['T_raw_cam'];dvec=T[:3,3]-old[:3,3];dp=float(np.linalg.norm(dvec));dr=pm.geodesic_angle_deg(T[:3,:3],old[:3,:3])
            if extra is not None and extra[i]:
                # Depth-prior frames move along the line of sight by design (bounded by the corner fit and the
                # posterior sigma); the optimiser-shift guard is applied to the LATERAL displacement only.
                ray=old[:3,3]/max(float(np.linalg.norm(old[:3,3])),1e-9);along=float(np.dot(dvec,ray))
                rr['delta_depth_along_ray_mm']=round(along,4);dp=float(np.linalg.norm(dvec-along*ray))
            obs=records[i]['used_obs'];mids=sorted(obs)
            if mids:
                obj=np.vstack([proc.solver.corners3d_body[m] for m in mids]);uv=np.vstack([obs[m]['corners'] for m in mids])
                pr=cv2.projectPoints(obj,*pm.T_to_rt(T),proc.K,proc.dist)[0].reshape(-1,2)
                rr['reprojection_error_px']=float(np.mean(np.linalg.norm(pr-uv,axis=1)))
                sig_z_opt=fast_fisher_sigma_z_mm(T,obs,proc.solver,proc.K,proc.dist)
            rr.update(delta_xyz_mm=dp,delta_rotation_deg=dr,fisher_sigma_z_mm=round(sig_z_opt,3) if math.isfinite(sig_z_opt) else math.nan,
                      review_status='REVIEW_REQUIRED' if (dp>10 or dr>5) else 'PROVISIONAL_OPTIMIZED')
        else:
            rr['fisher_sigma_z_mm']=math.nan
        t_info=classify_trust_tier(rr.get('pose_status','TRACKING_LOST'),records[i]['used_obs'],T,rr.get('reprojection_error_px'),sig_z_opt,
                                   rr.get('dual_score_margin'),review_status=rr.get('review_status',''),delta_xyz_mm=dp,delta_rot_deg=dr,processed=True)
        rr.update(t_info)
        if t_info['review_required'] and T is not None:rr['review_status']='REVIEW_REQUIRED'
        out_rows.append(rr)
    return out_rows

def overlay_frame(image,row,corners,T,proc):
    vis=image.copy()
    for m,c in corners.items():
        uv=np.rint(c).astype(np.int32);color=(0,190,255) if row['pose_status']=='OPTICAL_FLOW_PNP' else (60,230,60)
        cv2.polylines(vis,[uv],True,color,2)
        cv2.putText(vis,str(m),tuple(uv.mean(0).astype(int)),cv2.FONT_HERSHEY_SIMPLEX,.5,color,1)
        for i,p in enumerate(uv):cv2.putText(vis,str(i),tuple(p),cv2.FONT_HERSHEY_SIMPLEX,.3,(255,255,255),1)
    if T is not None:
        tip=proc.tip_offset
        nominal_bristle_root=tip+np.array([0.,0.,proc.bristle_length_mm])
        obj=np.vstack((np.array([[0,0,0],[20,0,0],[0,20,0],[0,0,20]],float),tip,nominal_bristle_root))
        rv,tv=pm.T_to_rt(T);uv=cv2.projectPoints(obj,rv,tv,proc.K,proc.dist)[0].reshape(-1,2)
        if np.isfinite(uv).all() and np.max(np.abs(uv))<1e6:
            p=np.rint(uv).astype(int)
            for j,col in [(1,(0,0,255)),(2,(0,255,0)),(3,(255,100,0)),(4,(0,255,255))]:cv2.line(vis,tuple(p[0]),tuple(p[j]),col,2)
            cv2.line(vis,tuple(p[5]),tuple(p[4]),(0,140,255),3)
    h,w=vis.shape[:2];bar=min(106,h//4);cv2.rectangle(vis,(0,h-bar),(w,h),(15,20,25),-1)
    def number(key):
        v=float(row.get(key,math.nan));return f'{v:.2f}' if math.isfinite(v) else 'NaN'
    age_v=float(row.get('result_age_ms',math.nan))
    age_txt=f"age={age_v:.1f}ms" if math.isfinite(age_v) else ("offline_accuracy" if row.get('timestamp_origin')=='OFFLINE_OPTIMIZED_USES_FUTURE_FRAMES' else "age=N/A")
    if proc is not None:
        dimension_txt=f"nominal tip {proc.marker_base_to_tip_mm:g}mm / bristles {proc.bristle_length_mm:g}mm"
    elif row.get('marker_base_to_tip_mm') is not None and row.get('brush_bristle_length_mm') is not None:
        dimension_txt=f"nominal tip {float(row['marker_base_to_tip_mm']):g}mm / bristles {float(row['brush_bristle_length_mm']):g}mm"
    else:
        dimension_txt='nominal dimensions unavailable'
    lines=[f"F={row['frame_id']} PTS={row['pts']} t={row['timestamp_s']:.6f}s {row.get('trajectory_status',row['pose_status'])} | {row['pose_status']}",
           f"XYZ mm: {number('x_mm')}  {number('y_mm')}  {number('z_mm')} | RPY deg: {number('roll_deg')}  {number('pitch_deg')}  {number('yaw_deg')}",
           f"PROVISIONAL_CALIBRATION | camera frame | {dimension_txt} | {row.get('review_status','RAW')} | {age_txt}"]
    for i,line in enumerate(lines):
        scale=min(.65,max(.25,(w-20)/max(1,cv2.getTextSize(line,cv2.FONT_HERSHEY_SIMPLEX,1,1)[0][0])))
        cv2.putText(vis,line,(10,h-bar+int((i+1)*bar/3)-8),cv2.FONT_HERSHEY_SIMPLEX,scale,(230,240,230),1,cv2.LINE_AA)
    return vis

class ExactVideoWriter:
    def __init__(self,path,metadata):
        self.container=av.open(str(path),'w');rate=Fraction(metadata['fps_rational']) if metadata['fps_rational'] not in ('None',None) else Fraction(30)
        self.stream=self.container.add_stream('libx264',rate=rate,options={'preset':'veryfast','crf':'20','tune':'zerolatency'});self.stream.width=metadata['width'];self.stream.height=metadata['height']
        self.stream.pix_fmt='yuv420p';self.tb=Fraction(metadata['time_base']);self.stream.time_base=self.tb
        self.stream.codec_context.time_base=self.tb;self.stream.codec_context.max_b_frames=0;self.stream.bit_rate=9_000_000
    def write(self,image,pts):
        if pts is None:raise ValueError('Exact overlay requires source PTS; CSV retains estimated timestamps separately')
        f=av.VideoFrame.from_ndarray(image,format='bgr24');f.pts=int(pts);f.time_base=self.tb
        for packet in self.stream.encode(f):self.container.mux(packet)
    def close(self):
        if self.container is None:return
        for packet in self.stream.encode():self.container.mux(packet)
        self.container.close();self.container=None

def verify_overlay(path,timeline):
    count=0;delta=0.
    with av.open(str(path)) as c:
        for f in c.decode(video=0):
            if count>=len(timeline):raise ValueError('Extra overlay frame')
            r=timeline[count];delta=max(delta,abs(float(f.pts*f.time_base)-float(r['timestamp_s'])));count+=1
    if count!=len(timeline) or delta>1e-6:raise ValueError(f'Overlay timeline mismatch: {count}, {delta}s')
    return dict(decoded_frames=count,max_timestamp_delta_s=delta)

def _mask_confirmed_rows(final_rows):
    pose_num_keys=('x_mm','y_mm','z_mm','roll_deg','pitch_deg','yaw_deg','qx','qy','qz','qw',
                   'x_B0_mm','y_B0_mm','z_B0_mm','roll_B0_deg','pitch_B0_deg','yaw_B0_deg','qx_B0','qy_B0','qz_B0','qw_B0',
                   'tcp_x_B0_mm','tcp_y_B0_mm','tcp_z_B0_mm','tip_x_B0_mm','tip_y_B0_mm','tip_z_B0_mm',
                   'x_rel_mm','y_rel_mm','z_rel_mm','roll_rel_deg','pitch_rel_deg','yaw_rel_deg','qx_rel','qy_rel','qz_rel','qw_rel',
                   'tcp_x_cam_mm','tcp_y_cam_mm','tcp_z_cam_mm','tip_x_cam_mm','tip_y_cam_mm','tip_z_cam_mm',
                   'tcp_x_rel_mm','tcp_y_rel_mm','tcp_z_rel_mm','tip_x_rel_mm','tip_y_rel_mm','tip_z_rel_mm')
    out=[]
    for r in final_rows:
        rr=dict(r)
        if not bool(rr.get('accepted_intrinsic',False)):
            for k in pose_num_keys:
                if k in rr:rr[k]=math.nan
            rr['official_confirmed']=False
            rr['trajectory_status']='REVIEW_MASKED_NOT_CONFIRMED' if rr.get('has_numerical_pose') else rr.get('trajectory_status','LOST')
        else:
            rr['official_confirmed']=True
        out.append(rr)
    return out

_BG_SENTINEL = object()

def _process_rss_mb():
    """Return current process working-set RSS in MiB on Windows, or NaN if unavailable."""
    try:
        class _PMC(ctypes.Structure):
            _fields_ = [
                ('cb', ctypes.c_uint32), ('PageFaultCount', ctypes.c_uint32),
                ('PeakWorkingSetSize', ctypes.c_size_t), ('WorkingSetSize', ctypes.c_size_t),
                ('QuotaPeakPagedPoolUsage', ctypes.c_size_t), ('QuotaPagedPoolUsage', ctypes.c_size_t),
                ('QuotaPeakNonPagedPoolUsage', ctypes.c_size_t), ('QuotaNonPagedPoolUsage', ctypes.c_size_t),
                ('PagefileUsage', ctypes.c_size_t), ('PeakPagefileUsage', ctypes.c_size_t),
            ]
        k32 = ctypes.WinDLL('kernel32', use_last_error=True)
        k32.GetCurrentProcess.restype = ctypes.c_void_p
        fn = getattr(k32, 'K32GetProcessMemoryInfo', None)
        if fn is None:
            psapi = ctypes.WinDLL('psapi', use_last_error=True)
            fn = psapi.GetProcessMemoryInfo
        fn.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_uint32]
        fn.restype = ctypes.c_int
        pmc = _PMC(); pmc.cb = ctypes.sizeof(_PMC)
        proc = k32.GetCurrentProcess()
        if fn(proc, ctypes.byref(pmc), pmc.cb):
            return round(pmc.WorkingSetSize / (1024.0 * 1024.0), 2)
    except Exception:
        pass
    return math.nan


class _DurableBackgroundWriter:
    """Separates required pose persistence from optional preview/overlay with bounded waits and fault propagation."""

    def __init__(self, consume_pose_fn, consume_overlay_fn=None, consume_preview_fn=None,
                 pose_queue_maxsize=64, overlay_queue_maxsize=16, put_timeout_s=5.0, put_poll_s=0.1):
        self.consume_pose_fn = consume_pose_fn
        self.consume_overlay_fn = consume_overlay_fn
        self.consume_preview_fn = consume_preview_fn
        self.pose_q = queue.Queue(maxsize=max(1, int(pose_queue_maxsize)))
        self.overlay_q = queue.Queue(maxsize=max(1, int(overlay_queue_maxsize))) if consume_overlay_fn else None
        self.put_timeout_s = max(0.05, float(put_timeout_s))
        self.put_poll_s = min(0.1, max(0.01, float(put_poll_s)))
        self.stop_immediate = threading.Event()
        self.failed_event = threading.Event()
        self.writer_error = None
        self.overlay_error = None
        self.writer_stalled = False
        self.poses_produced = 0
        self.poses_written = 0
        self.overlay_produced = 0
        self.overlay_written = 0
        self.overlay_dropped = 0
        self.preview_emitted = 0
        self.preview_dropped = 0
        self.preview_errors = 0
        self.max_pose_q_depth = 0
        self.max_overlay_q_depth = 0
        self.put_wait_ms = []
        self.drain_elapsed_ms = 0.0
        self.peak_rss_mb = _process_rss_mb()
        self._prev_lock = threading.Lock()
        self._prev_cv = threading.Condition(self._prev_lock)
        self._prev_latest = None
        self._prev_done = False

        self.pose_thread = threading.Thread(target=self._run_pose_worker, name='pose-bg-writer', daemon=True)
        self.pose_thread.start()
        self.overlay_thread = None
        if self.overlay_q is not None:
            self.overlay_thread = threading.Thread(target=self._run_overlay_worker, name='overlay-bg-writer', daemon=True)
            self.overlay_thread.start()
        self.preview_thread = None
        if self.consume_preview_fn is not None:
            self.preview_thread = threading.Thread(target=self._run_preview_worker, name='preview-bg-worker', daemon=True)
            self.preview_thread.start()

    def _update_rss(self):
        rss = _process_rss_mb()
        if math.isfinite(rss) and (not math.isfinite(self.peak_rss_mb) or rss > self.peak_rss_mb):
            self.peak_rss_mb = rss

    def _run_pose_worker(self):
        try:
            while not self.stop_immediate.is_set():
                try:
                    item = self.pose_q.get(timeout=0.1)
                except queue.Empty:
                    continue
                if item is _BG_SENTINEL:
                    break
                self.consume_pose_fn(item)
                self.poses_written += 1
        except Exception as exc:
            self.writer_error = exc
            self.failed_event.set()
            self.stop_immediate.set()

    def _run_overlay_worker(self):
        try:
            while not self.stop_immediate.is_set():
                try:
                    item = self.overlay_q.get(timeout=0.1)
                except queue.Empty:
                    continue
                if item is _BG_SENTINEL:
                    break
                self.consume_overlay_fn(item)
                self.overlay_written += 1
        except Exception as exc:
            # Optional overlay failures never silently mask pose persistence; capture error clearly.
            self.overlay_error = exc

    def _run_preview_worker(self):
        while not self.stop_immediate.is_set():
            with self._prev_lock:
                self._prev_cv.wait_for(lambda: self._prev_latest is not None or self._prev_done or self.stop_immediate.is_set(), timeout=0.1)
                if self.stop_immediate.is_set():
                    break
                item = self._prev_latest
                self._prev_latest = None
                done = self._prev_done
            if item is not None:
                try:
                    self.consume_preview_fn(item)
                    self.preview_emitted += 1
                except Exception:
                    self.preview_errors += 1
            if done and item is None:
                break

    def enqueue_pose(self, item, cancel):
        self.poses_produced += 1
        t0 = time.perf_counter()
        while True:
            if self.writer_error is not None:
                raise self.writer_error
            if cancel.is_set():
                return False
            if not self.pose_thread.is_alive():
                raise RuntimeError(self.writer_error or 'Pose background writer exited unexpectedly')
            try:
                self.pose_q.put(item, timeout=self.put_poll_s)
                self.max_pose_q_depth = max(self.max_pose_q_depth, self.pose_q.qsize())
                self.put_wait_ms.append((time.perf_counter() - t0) * 1000.0)
                self._update_rss()
                return True
            except queue.Full:
                if self.writer_error is not None:
                    raise self.writer_error
                if cancel.is_set():
                    return False
                if (time.perf_counter() - t0) >= self.put_timeout_s:
                    raise TimeoutError(f'Pose background writer queue stalled (full >= {self.put_timeout_s:.2f}s)')

    def enqueue_overlay(self, item, cancel):
        if self.overlay_q is None or self.overlay_error is not None or cancel.is_set():
            if self.overlay_q is not None:
                self.overlay_produced += 1
                self.overlay_dropped += 1
            return False
        self.overlay_produced += 1
        try:
            self.overlay_q.put_nowait(item)
            self.max_overlay_q_depth = max(self.max_overlay_q_depth, self.overlay_q.qsize())
            return True
        except queue.Full:
            self.overlay_dropped += 1
            return False

    def publish_preview(self, item):
        if self.preview_thread is None or self.stop_immediate.is_set():
            return
        with self._prev_lock:
            if self._prev_latest is not None:
                self.preview_dropped += 1
            self._prev_latest = item
            self._prev_cv.notify()

    def close(self, cancel, drain_timeout_s=10.0, flush=True):
        t0 = time.perf_counter()
        with self._prev_lock:
            self._prev_done = True
            self._prev_cv.notify_all()
        if self.preview_thread is not None:
            self.preview_thread.join(timeout=1.5)
        if not flush or self.writer_error is not None:
            self.stop_immediate.set()
        else:
            # Wait bounded time if queue currently full before inserting sentinel
            deadline = time.perf_counter() + float(drain_timeout_s)
            inserted = False
            while time.perf_counter() < deadline:
                if self.writer_error is not None or not self.pose_thread.is_alive():
                    break
                if cancel.is_set() and self.pose_q.full():
                    self.stop_immediate.set()
                    break
                try:
                    self.pose_q.put(_BG_SENTINEL, timeout=min(0.1, max(0.01, deadline - time.perf_counter())))
                    inserted = True
                    break
                except queue.Full:
                    continue
            if not inserted and self.writer_error is None:
                self.stop_immediate.set()
        self.pose_thread.join(timeout=max(0.2, float(drain_timeout_s)))
        if self.pose_thread.is_alive():
            self.writer_stalled = True
            self.stop_immediate.set()
        if self.overlay_thread is not None:
            if not flush or self.overlay_error is not None or self.stop_immediate.is_set():
                pass
            else:
                try:
                    self.overlay_q.put(_BG_SENTINEL, timeout=0.5)
                except queue.Full:
                    pass
            self.overlay_thread.join(timeout=2.0)
        self.drain_elapsed_ms = round((time.perf_counter() - t0) * 1000.0, 2)
        self._update_rss()

    def stats(self):
        unwritten = max(0, self.poses_produced - self.poses_written)
        return dict(
            poses_produced=int(self.poses_produced),
            poses_written=int(self.poses_written),
            poses_unwritten=int(unwritten),
            pose_queue_maxsize=int(self.pose_q.maxsize),
            max_queue_depth=int(self.max_pose_q_depth),
            put_wait_ms=opt._stat_full(self.put_wait_ms),
            drain_elapsed_ms=float(self.drain_elapsed_ms),
            peak_rss_mb=self.peak_rss_mb if math.isfinite(self.peak_rss_mb) else None,
            writer_stalled=bool(self.writer_stalled),
            writer_error=str(self.writer_error) if self.writer_error is not None else None,
            overlay_produced=int(self.overlay_produced),
            overlay_written=int(self.overlay_written),
            overlay_dropped=int(self.overlay_dropped),
            overlay_queue_maxsize=int(self.overlay_q.maxsize) if self.overlay_q is not None else 0,
            max_overlay_q_depth=int(self.max_overlay_q_depth),
            overlay_error=str(self.overlay_error) if self.overlay_error is not None else None,
            preview_emitted=int(self.preview_emitted),
            preview_dropped=int(self.preview_dropped),
            preview_errors=int(self.preview_errors),
        )


def _tool_cfg():
    try:return json.loads((TOOL/'configs/tool_config.json').read_text('utf-8-sig'))
    except Exception:return {}

def _apply_session_focal_from_sheet(source,cal_path,cal):
    """Zoom lens: check fx against the writing sheet in the first frames (core/do_the_but_tu_video/sheet_focal.py). Start-up only."""
    cfg=_tool_cfg()
    if not cfg.get('session_focal_from_sheet',True):return dict(enabled=False)
    try:
        from . import sheet_focal as sf
        sheet=tuple(cfg.get('sheet_size_mm',[210.0,297.0]))
        quads=sf.collect_sheet_quads(source)
        est=sf.estimate_focal_from_quads(quads,np.asarray(cal['camera_matrix'],float),np.asarray(cal['dist_coeffs'],float),sheet_mm=sheet)
        est=sf.check_exif_focal(source,est)
        est['enabled']=True;est['policy']='STARTUP_FIRST_FRAMES_SHEET_CORNERS_PROVISIONAL'
        if est.get('accepted'):save_json(cal_path,sf.apply_to_calibration(cal,est))
        return est
    except Exception as e:
        return dict(enabled=True,accepted=False,reason=f'ERROR: {type(e).__name__}: {e}')

def run_video(source,output_root=TOOL/'outputs',geometry=TOOL/'configs/marker_geometry_24face_transfer_40_47.json',calibration=TOOL/'configs/camera_calibration.json',
              mode='accuracy',detector=None,max_frames=None,render=True,progress=None,cancel=None,pause=None,
              overlay_timing='auto',writer_timeout_s=5.0,pose_queue_maxsize=64,optimization_stage='b1',run_dir_name=None,
              layout_selfcal=None):
    progress=progress or (lambda event:None);cancel=cancel or threading.Event()
    source=Path(source).resolve();output_root=Path(output_root).resolve()
    if output_root.is_relative_to(Path('E:/datn').resolve()):raise ValueError('E:/datn is read-only')
    if mode not in ('accuracy','causal','realtime'):raise ValueError('Unknown mode')
    opt_stage=str(optimization_stage).lower()
    if opt_stage not in ('b1','b2','raw'):raise ValueError(f'Unknown optimization_stage: {optimization_stage}')
    started=time.perf_counter()
    t_sha0=time.perf_counter();digest=sha256_file(source);startup_sha_ms=(time.perf_counter()-t_sha0)*1000
    t_vl0=time.perf_counter();meta=VideoLoader(source).metadata;startup_vl_ms=(time.perf_counter()-t_vl0)*1000
    name=datetime.now(_TZ_VN_SAFE).strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:6]
    folder_name=str(run_dir_name) if run_dir_name else (source.stem+'_'+digest[:8]+'_'+name)
    out=output_root/folder_name;out.mkdir(parents=True,exist_ok=False)
    cfg=out/'configs';cfg.mkdir()
    try:
        shutil.copyfile(geometry,cfg/'geometry.json');validate_geometry_configuration(cfg/'geometry.json')
        shutil.copyfile(calibration,cfg/'calibration_original.json')
        cal_eff=prepare_calibration(calibration,(meta['width'],meta['height']),cfg/'calibration_effective.json')
        shutil.copyfile(TOOL/'configs/mechanical_geometry.json',cfg/'mechanical_geometry.json')
        session_focal=_apply_session_focal_from_sheet(source,cfg/'calibration_effective.json',cal_eff)
    except Exception as e:
        save_json(out/'manifest.json',dict(status='FAILED',source=str(source),source_sha256_before=digest,error=str(e),phase='CONFIGURATION'))
        save_json(out/'errors.json',[dict(error_type=type(e).__name__,message=str(e))]);raise
    profile=detector or 'sharpness_roi'
    t_pi0=time.perf_counter()
    if layout_selfcal is None:
        try:layout_selfcal=bool(json.loads((TOOL/'configs/tool_config.json').read_text('utf-8')).get('session_layout_selfcal',True))
        except Exception:layout_selfcal=True
    proc=CausalStreamingPoseProcessor(cfg/'geometry.json',cfg/'calibration_effective.json',cfg/'mechanical_geometry.json',
                                      detector_mode=profile,low_latency=(mode=='realtime'),
                                      layout_selfcal=bool(layout_selfcal) and mode!='accuracy')
    startup_proc_ms=(time.perf_counter()-t_pi0)*1000
    startup_total_ms=(time.perf_counter()-started)*1000
    overlay_mode = overlay_timing
    if overlay_mode == 'auto':
        overlay_mode = 'post' if mode in ('accuracy', 'realtime') else 'inline'
    if overlay_mode not in ('inline', 'post', 'none'):
        raise ValueError(f'Unknown overlay_timing: {overlay_timing}')

    opt_policy_map={
        'b1':'B1_PER_FRAME_WEIGHTED_SE3_DEFAULT',
        'b2':'B2_EXPERIMENTAL_TEMPORAL_SE3',
        'raw':'RAW_NO_OPTIMIZATION',
    }
    effective_opt_stage=opt_stage if mode=='accuracy' else 'causal_streaming'
    effective_opt_policy=opt_policy_map[opt_stage] if mode=='accuracy' else 'CAUSAL_STREAMING_NO_FUTURE_FRAMES'
    manifest=dict(status='RUNNING',source=str(source),source_sha256_before=digest,metadata=meta,mode=mode,detector=profile,
                  overlay_timing=overlay_mode,
                  optimization_stage=effective_opt_stage,
                  optimization_policy=effective_opt_policy,
                  optimization_stage_status=('EXPERIMENTAL_TEMPORAL_B2' if (mode=='accuracy' and opt_stage=='b2') else ('DEFAULT_UNIFIED_B1' if mode=='accuracy' else 'CAUSAL_STREAMING')),
                  calibration_status='PROVISIONAL_CALIBRATION',geometry_sha256=sha256_file(cfg/'geometry.json'),
                  calibration_sha256=sha256_file(cfg/'calibration_original.json'),camera_to_robot_calibrated=False,
                  session_focal=session_focal,
                  confidence_policy='UN_CALIBRATED_HEURISTIC_SCORE_NOT_ACCURACY_PROBABILITY',
                  interpretation='Marker body pose, not directly measured bristle tip; character identity is the input filename.',
                  algorithm='Audited causal PnP + unified per-frame B1 default (optional experimental B2), no ink/skeleton/robot dependency')
    manifest['sigma_z_audit']=dict(
        metric='fisher_sigma_z_mm',
        corner_pixel_noise_sigma_px=1.5,
        cov_damping=1e-9,
        included_sources=['isotropized_corner_reprojection_jacobian_SE3_left'],
        fixed_as_exact_provisional=['geometry_24face_positions','camera_intrinsics_provisional','distortion_coeffs'],
        excluded_error_sources=[
            'sticker_placement_tolerance',
            'polyhedral_face_printing_error',
            'camera_extrinsics_uncertainty',
            'lens_focus_or_motion_blur_bias',
            'brush_bristle_flex_and_tip_offset_tolerance',
            'rolling_shutter_timing_skew',
        ],
        policy='PRECISION_FLOOR_UNDER_IDEALIZED_CORNER_NOISE_ONLY_NOT_PHYSICAL_ACCURACY_BOUND',
    )
    manifest['algorithm_files_sha256']={str(p.relative_to(ROOT)):sha256_file(p) for p in [Path(__file__),ROOT/'core/do_the_but_tu_video/causal24.py',ROOT/'core/do_the_but_tu_video/polyhedral24.py',ROOT/'core/do_the_but_tu_video/temporal24.py',ROOT/'core/do_the_but_tu_video/layout_selfcal.py',ROOT/'core/do_the_but_tu_video/se3_filter.py']}
    manifest['session_layout']=dict(enabled=bool(layout_selfcal),status='PENDING' if layout_selfcal else 'DISABLED',
                                    policy='SESSION_BA_TWO_FOLD_HOLDOUT_GATE; CAD layout kept unless accepted; geometry_sha256 above is the CAD input')
    manifest['realtime_filter']=dict(label='DERIVED_CAUSAL_CV_SE3_FILTER',columns='*_filt_*',params=proc.pose_filter.params if proc.pose_filter else None,
                                     note='Separate derived channel; measured columns unchanged; NaN when no measurement or outlier')
    manifest['detector_min_perimeter_px']=proc.min_marker_perimeter_px
    manifest['mechanical_geometry_sha256']=sha256_file(cfg/'mechanical_geometry.json')
    manifest['mechanical_dimensions']=dict(brush_bristle_length_mm=proc.bristle_length_mm,marker_base_to_tip_mm=proc.marker_base_to_tip_mm,
                                           tcp_rigid_offset=proc.tcp_offset.tolist(),nominal_tip_offset=proc.tip_offset.tolist(),
                                           status='USER_SPECIFIED_NOMINAL_DIMENSIONS_NOT_PIVOT_OR_FLEX_CALIBRATION')
    manifest['reported_camera_setup']=snapshot_reported_camera_setup(cfg)
    save_json(out/'manifest.json',manifest)
    timeline=[];rows=[];records=[];detections=[];corners=[];qualities=[];dual_rows=[];single_cands={};drop_ids=[];drop_records=[]
    writer=None;errors=[];producer=None;bg_writer=None
    poses_produced_sync=0;poses_written_sync=0
    async_obs_ms=[];async_ov_draw_ms=[];async_ov_enc_ms=[];async_prev_ms=[];jsonl_ms=[];export_ms=[]
    live_file=(out/'pose_causal_live.jsonl').open('x',encoding='utf-8',buffering=65536)
    try:
        packets=iter(VideoLoader(source).frames());limit=max_frames
        def obtain():
            t=time.perf_counter();rec=next(packets);return rec,(time.perf_counter()-t)*1000
        slot={'item':None,'done':False,'error':None};condition=threading.Condition()
        def _consume_preview(p_item):
            bgr_p,row_p,used_p,T_p=p_item
            td0=time.perf_counter()
            vis_p=overlay_frame(bgr_p,row_p,{m:c for m,c in used_p.items() if str(m) in str(row_p['used_marker_ids']).split(';')},T_p,proc)
            async_ov_draw_ms.append((time.perf_counter()-td0)*1000)
            tp0=time.perf_counter()
            pw=min(960,meta['width']);ph=int(meta['height']*pw/meta['width'])
            preview=cv2.resize(vis_p,(pw,ph))
            async_prev_ms.append((time.perf_counter()-tp0)*1000)
            progress(dict(kind='frame',row=row_p,preview=preview,output=str(out)))

        if mode=='realtime':
            def produce():
                first=None;wall0=time.perf_counter();n=0
                try:
                    while not cancel.is_set() and (limit is None or n<limit):
                        try:rec,read_ms=obtain()
                        except StopIteration:break
                        if rec.decode_status!='OK':
                            timeline.append(rec.row());raise DecodeFailure(rec.error)
                        tl_r=rec.row();timeline.append(tl_r);n+=1
                        if first is None:first=rec.timestamp_s
                        if rec.timestamp_s is None:raise ValueError('Realtime pacing requires timestamps')
                        due=wall0+rec.timestamp_s-first
                        if cancel.wait(max(0,due-time.perf_counter())):break
                        t_now=time.perf_counter()
                        with condition:
                            if slot['item'] is not None:
                                old_rec,_,old_enq=slot['item']
                                drop_ids.append(old_rec.frame_id)
                                drop_records.append((old_rec.row(),old_enq,t_now))
                            slot['item']=(rec,read_ms,t_now);condition.notify()
                except Exception as e:slot['error']=e
                finally:
                    with condition:slot['done']=True;condition.notify()
            producer=threading.Thread(target=produce,daemon=True);producer.start()

            def _consume_pose(item):
                gray_half_i,row_i,used_i,d_dets,d_srcs,p_cache,fp_cache,r_idx,line_i=item
                if line_i is not None:
                    live_file.write(line_i)
                    if r_idx%25==0:
                        live_file.flush()
                to0=time.perf_counter()
                obs_i,crns_i,_,qual_i=observation_rows(
                    proc,None,row_i,used_i,gray_override=gray_half_i,direct_dets_override=d_dets,
                    direct_srcs_override=d_srcs,pat_cache=p_cache,flow_pat_cache=fp_cache,lap_subsample=1)
                async_obs_ms.append((time.perf_counter()-to0)*1000)
                detections.extend(obs_i);corners.extend(crns_i);qualities.append(qual_i)

            def _consume_overlay(o_item):
                nonlocal writer
                bgr_o,row_o,used_o,T_o,pts_o=o_item
                td0=time.perf_counter()
                vis_o=overlay_frame(bgr_o,row_o,{m:c for m,c in used_o.items() if str(m) in str(row_o['used_marker_ids']).split(';')},T_o,proc)
                async_ov_draw_ms.append((time.perf_counter()-td0)*1000)
                te0=time.perf_counter()
                if writer is None:writer=ExactVideoWriter(out/'pose_overlay.mp4',meta)
                writer.write(vis_o,pts_o)
                async_ov_enc_ms.append((time.perf_counter()-te0)*1000)

            bg_writer=_DurableBackgroundWriter(
                consume_pose_fn=_consume_pose,
                consume_overlay_fn=_consume_overlay if (render and overlay_mode=='inline') else None,
                consume_preview_fn=_consume_preview,
                pose_queue_maxsize=pose_queue_maxsize,
                overlay_queue_maxsize=16,
                put_timeout_s=writer_timeout_s,
            )
        else:
            bg_writer=_DurableBackgroundWriter(
                consume_pose_fn=lambda _item:None,
                consume_overlay_fn=None,
                consume_preview_fn=_consume_preview,
                pose_queue_maxsize=8,
                put_timeout_s=writer_timeout_s,
            )

        loop_started=time.perf_counter()
        while not cancel.is_set() and (limit is None or mode=='realtime' or len(rows)<limit):
            if mode=='realtime' and bg_writer.writer_error is not None:
                raise bg_writer.writer_error
            if pause is not None:
                while pause.is_set() and not cancel.is_set():cancel.wait(.05)
            if cancel.is_set():break
            if mode=='realtime':
                with condition:
                    condition.wait_for(lambda:slot['item'] is not None or slot['done'],timeout=.1)
                    if slot['item'] is None:
                        if slot['done']:break
                        continue
                    rec,read_ms,enqueued=slot['item'];slot['item']=None
            else:
                try:rec,read_ms=obtain()
                except StopIteration:break
                timeline.append(rec.row());enqueued=time.perf_counter()
            if rec.decode_status!='OK':raise DecodeFailure(rec.error)
            if rec.timestamp_s is None:raise ValueError('Frame timestamp unavailable')
            if rows and rec.timestamp_s<=rows[-1]['timestamp_s']:raise ValueError('Non-monotonic source timestamp')
            pkt=dict(frame_id=rec.frame_id,pts=rec.pts,timestamp_s=rec.timestamp_s,time_base=rec.time_base,bgr=rec.image,read_decode_ms=read_ms)
            row,T,used=proc.process_frame(pkt,frame_enqueued_mono_s=enqueued,timestamp_origin='SIMULATED_VIDEO_QUEUE_PUBLISH_TIME' if mode=='realtime' else 'OFFLINE_STREAM_DECODE')
            tex0=time.perf_counter()
            if mode=='realtime':
                selected=extract_selected_obs(proc,row,used)
            else:
                obs,crns,selected,quality=observation_rows(proc,rec.image,row,used);detections.extend(obs);corners.extend(crns);qualities.append(quality)
            sig_z=fast_fisher_sigma_z_mm(T,selected,proc.solver,proc.K,proc.dist)
            coord_f='B0_RELATIVE' if (proc.T_ref_inv is not None and T is not None) else 'CAMERA_FRAME'
            row.update(timestamp_source=rec.timestamp_source,trajectory_status='RAW_OBSERVED' if T is not None else 'LOST',
                       review_status='PROVISIONAL',processed=True,fisher_sigma_z_mm=round(sig_z,3) if math.isfinite(sig_z) else math.nan,
                       coordinate_frame=coord_f,confidence_policy='UN_CALIBRATED_HEURISTIC_SCORE_NOT_ACCURACY_PROBABILITY',
                       source_sha256=digest,brush_bristle_length_mm=proc.bristle_length_mm,
                       marker_base_to_tip_mm=proc.marker_base_to_tip_mm,nominal_tip_offset_z_mm=float(proc.tip_offset[2]),tcp_offset_z_mm=float(proc.tcp_offset[2]))
            row.update(classify_trust_tier(row['pose_status'],selected,T,row.get('reprojection_error_px'),sig_z,row.get('dual_score_margin'),
                                           review_status=row['review_status'],forensic_verdict='',processed=True))
            export_ms.append((time.perf_counter()-tex0)*1000)
            tj0=time.perf_counter()
            ready=time.perf_counter();row.update(t_result_ready_mono_s=ready,result_age_ms=(ready-enqueued)*1000,
                                                processing_wall_ms=(ready-float(row['t_proc_start_mono_s']))*1000)
            line_s=json.dumps(strict_json(row),ensure_ascii=False,allow_nan=False)+'\n'
            if mode!='realtime':
                poses_produced_sync+=1
                live_file.write(line_s);live_file.flush()
                poses_written_sync+=1
            jsonl_ms.append((time.perf_counter()-tj0)*1000)
            rows.append(row)
            drec=dual_hypothesis_record(rec.frame_id,rec.timestamp_s,'STREAMING_CAUSAL_PAST_ONLY',row['pose_status'],getattr(proc,'last_dual_hypotheses',None))
            if drec is not None:dual_rows.append(drec)
            if len(proc.last_direct_detections)==1:
                single_cands[len(rows)-1]={m:c.copy() for m,c in proc.last_direct_detections.items()}
            records.append(dict(frame_id=rec.frame_id,timestamp_s=rec.timestamp_s,is_raw_observed=T is not None,
                                T_raw_cam=T.copy() if T is not None else None,used_obs=selected,raw_pose_status=row['pose_status']))
            if mode=='realtime':
                # Pre-populate pattern cache for any direct detections not yet in cache so background writer never needs full-res gray.
                p_cache=dict(proc.last_pattern_metrics)
                for m_d,c_d in proc.last_direct_detections.items():
                    if m_d not in p_cache:p_cache[m_d]=proc.pattern_val.assess(proc.prev_gray,c_d,m_d)
                fp_cache=dict(proc.last_flow_pattern_metrics)
                if row['pose_status']=='OPTICAL_FLOW_PNP':
                    for m_f,c_f in used.items():
                        if m_f not in fp_cache:fp_cache[m_f]=proc.pattern_val.assess(proc.prev_gray,c_f,m_f)
                gray_half=proc.prev_gray[::2,::2].copy()
                bg_writer.enqueue_pose((
                    gray_half,dict(row),{m:c.copy() for m,c in used.items()},
                    dict(proc.last_direct_detections),dict(proc.last_direct_sources),
                    p_cache,fp_cache,len(rows),line_s
                ),cancel)
                if render and overlay_mode=='inline' and rec.pts is not None:
                    bg_writer.enqueue_overlay((rec.image,dict(row),{m:c.copy() for m,c in used.items()},T.copy() if T is not None else None,rec.pts),cancel)
                if len(rows)%3==1:
                    bg_writer.publish_preview((rec.image,dict(row),{m:c.copy() for m,c in used.items()},T.copy() if T is not None else None))
            else:
                if render and mode!='accuracy' and overlay_mode=='inline' and rec.pts is not None:
                    td0=time.perf_counter()
                    vis=overlay_frame(rec.image,row,{m:c for m,c in used.items() if str(m) in row['used_marker_ids'].split(';')},T,proc)
                    async_ov_draw_ms.append((time.perf_counter()-td0)*1000)
                    te0=time.perf_counter()
                    if writer is None:writer=ExactVideoWriter(out/'pose_overlay.mp4',meta)
                    writer.write(vis,rec.pts)
                    async_ov_enc_ms.append((time.perf_counter()-te0)*1000)
                if len(rows)%3==1:
                    bg_writer.publish_preview((rec.image,dict(row),{m:c for m,c in used.items()},T.copy() if T is not None else None))
            if len(rows)%100==0:progress(dict(kind='status',message=f'Đã xử lý {len(rows)} frame'))
        active_loop_s=max(1e-9,time.perf_counter()-loop_started)
        if producer is not None:
            if cancel.is_set():
                with condition:
                    if slot['item'] is not None:
                        old_rec,_,old_enq=slot['item']
                        drop_ids.append(old_rec.frame_id);drop_records.append((old_rec.row(),old_enq,time.perf_counter()))
                        slot['item']=None
            producer.join(timeout=5)
            if producer.is_alive():raise RuntimeError('Producer did not stop; run incomplete')
            if slot['error'] is not None:raise slot['error']
        if bg_writer is not None:
            drain_t=max(1.0,min(15.0,float(writer_timeout_s)*2.0))
            bg_writer.close(cancel,drain_timeout_s=drain_t,flush=(not cancel.is_set()))
            live_file.flush()
            if bg_writer.writer_error is not None:
                raise bg_writer.writer_error
            if bg_writer.writer_stalled and not cancel.is_set():
                raise TimeoutError('Background pose writer stalled during shutdown drain')
        if writer is not None:writer.close();writer=None
        t_shut0=time.perf_counter()
        save_csv(out/'trajectory_raw.csv',rows)
        final=list(rows);optimizer_logs=[];recovered_vs_causal=[];downgraded_vs_causal=[]
        if mode=='accuracy' and rows and not cancel.is_set() and layout_selfcal:
            progress(dict(kind='status',message='Tự hiệu chỉnh bố cục marker theo phiên (kiểm chứng chéo 2 nửa)'))
            lres=ls.calibrate_session_layout(proc.solver,proc.K,proc.dist,ls.frames_from_records(records,proc.valid_ids))
            proc.layout_result=lres
            if lres.get('accepted'):
                ls.apply_layout(proc.solver,lres)
                proc.layout_version=f"SESSION_SELFCAL_{lres['layout_id']}";proc.layout_state='SESSION_SELFCAL_ACTIVE'
                # Re-seat each raw pose on the session layout (same corners, LM only) so the B1 step checks
                # (delta > 10 mm / 5 deg -> REVIEW_REQUIRED) measure the optimiser, not the layout change.
                for rec_i in records:
                    T0=rec_i.get('T_raw_cam');obs=rec_i.get('used_obs') or {}
                    if T0 is None or not obs:continue
                    mids=sorted(obs);obj=np.vstack([proc.solver.corners3d_body[m] for m in mids]);uv=np.vstack([obs[m]['corners'] for m in mids])
                    rv0,tv0=pm.T_to_rt(T0)
                    rv1,tv1=cv2.solvePnPRefineLM(obj.reshape(-1,1,3),uv.reshape(-1,1,2),proc.K,proc.dist,rv0.copy(),tv0.copy())
                    T1=pm.rt_to_T(rv1,tv1)
                    if np.isfinite(T1).all() and T1[2,3]>proc.solver.min_depth_mm:
                        rec_i['T_raw_cam_cad']=T0;rec_i['T_raw_cam']=T1
            else:
                proc.layout_state='CAD_KEPT_SELFCAL_REJECTED'
        elif mode!='accuracy' and layout_selfcal:
            proc.finish_layout()
        if layout_selfcal and getattr(proc,'layout_result',None) is not None:
            lres=proc.layout_result
            manifest['session_layout'].update(status=proc.layout_state,version=proc.layout_version,
                                              switch_frame_id=getattr(proc,'layout_switch_frame_id',None),
                                              applies_to=('B1/final rows; trajectory_raw.csv stays on CAD layout' if mode=='accuracy' else 'rows from switch_frame_id onward (column layout_version)'),
                                              **ls.summary_for_manifest(lres))
            if lres.get('accepted'):
                snap=ls.write_layout_snapshot(cfg/'geometry.json',lres,cfg/'geometry_session_selfcal.json')
                manifest['session_layout']['geometry_snapshot']=str(snap.relative_to(out));manifest['session_layout']['geometry_snapshot_sha256']=sha256_file(snap)
        elif layout_selfcal:
            manifest['session_layout'].update(status=getattr(proc,'layout_state','UNKNOWN'),reason='NO_CALIBRATION_RESULT (too few multi-face frames or canceled)')
        if mode=='accuracy' and rows and not cancel.is_set():
            off_dual,recovered_vs_causal,downgraded_vs_causal=refine_single_marker_offline(rows,records,single_cands,proc)
            dual_rows.extend(off_dual)
            opt_out=optimize_records(records,proc,cancel,progress,stage=opt_stage)
            depth_extra=None
            if opt_stage=='b1':
                depth_extra=apply_offline_single_marker_depth_map(records,opt_out['T_b1'],opt_out['st_b1'],proc)
                manifest['single_marker_depth_map']=dict(label=dprior.ESTIMATOR_LABEL,frames=sum(1 for x in depth_extra if x),
                                                         policy='Offline prior = SE(3) interpolation of nearest multi-face frames within 0.30 s (uses future frames)')
            Ts=opt_out['T_selected'];statuses=opt_out['status_selected'];optimizer_logs=opt_out['audits']
            ref=proc.ref_fid
            final=_build_stage_rows(rows,records,Ts,statuses,ref,proc,effective_opt_stage,effective_opt_policy,extra=depth_extra)
            if opt_stage!='raw':
                b1_rows=_build_stage_rows(rows,records,opt_out['T_b1'],opt_out['st_b1'],ref,proc,'b1',opt_policy_map['b1'],extra=depth_extra)
                b2_rows=_build_stage_rows(rows,records,opt_out['T_b2'],opt_out['st_b2'],ref,proc,'b2',opt_policy_map['b2'])
                save_csv(out/'trajectory_b1.csv',b1_rows)
                save_csv(out/'trajectory_b2_experimental.csv',b2_rows)
            if render and not cancel.is_set():
                progress(dict(kind='status',message='Xuất overlay quỹ đạo và kiểm tra timestamp'))
                for rec in VideoLoader(source).frames():
                    if rec.frame_id is None:raise DecodeFailure(rec.error)
                    if rec.frame_id>=len(final) or cancel.is_set():break
                    i=rec.frame_id
                    if rec.pts is None:continue
                    if writer is None:writer=ExactVideoWriter(out/'pose_overlay.mp4',meta)
                    image=overlay_frame(rec.image,final[i],{m:d['corners'] for m,d in records[i]['used_obs'].items()},Ts[i],proc)
                    writer.write(image,rec.pts)
                if writer is not None:writer.close();writer=None
        elif mode=='realtime':
            if render and overlay_mode=='post' and rows and not cancel.is_set():
                progress(dict(kind='status',message='Xuất overlay quỹ đạo sau phiên realtime'))
                row_by_fid={int(r['frame_id']):(idx_r,r) for idx_r,r in enumerate(rows)}
                for rec in VideoLoader(source).frames():
                    if rec.frame_id is None:raise DecodeFailure(rec.error)
                    if cancel.is_set():break
                    hit=row_by_fid.get(int(rec.frame_id))
                    if hit is None or rec.pts is None:continue
                    idx_r,row_r=hit
                    td0=time.perf_counter()
                    image=overlay_frame(rec.image,row_r,{m:d['corners'] for m,d in records[idx_r]['used_obs'].items()},records[idx_r]['T_raw_cam'],proc)
                    async_ov_draw_ms.append((time.perf_counter()-td0)*1000)
                    te0=time.perf_counter()
                    if writer is None:writer=ExactVideoWriter(out/'pose_overlay.mp4',meta)
                    writer.write(image,rec.pts)
                    async_ov_enc_ms.append((time.perf_counter()-te0)*1000)
                if writer is not None:writer.close();writer=None
            dropped_rows=[build_not_processed_row(tl_r,t_enq,t_drp,ref_fid=proc.ref_fid) for tl_r,t_enq,t_drp in drop_records]
            ledger_rows=sorted(rows+dropped_rows,key=lambda r:int(r['frame_id']))
            save_csv(out/'realtime_full_ledger.csv',ledger_rows)
            with (out/'realtime_full_ledger.jsonl').open('w',encoding='utf-8') as lf:
                for lr in ledger_rows:
                    lf.write(json.dumps(strict_json(lr),ensure_ascii=False,allow_nan=False)+'\n')
            final=ledger_rows
        confirmed_rows=_mask_confirmed_rows(final)
        save_csv(out/'trajectory_final.csv',final)
        save_csv(out/'trajectory_diagnostic.csv',final)
        save_jsonl(out/'trajectory_diagnostic.jsonl',final)
        save_csv(out/'trajectory_confirmed.csv',confirmed_rows)
        save_jsonl(out/'trajectory_confirmed.jsonl',confirmed_rows)
        save_csv(out/'dual_hypotheses.csv',dual_rows)
        manifest['search_budget_exhausted_frames']=[int(r['frame_id']) for r in rows if r.get('pnp_search_budget_exhausted')]
        t_plot0=time.perf_counter()
        if final and not cancel.is_set():
            plot_src=[r for r in final if r.get('pose_status')!='NOT_PROCESSED'] or final
            plot_trajectory(out,[r for r in rows] or plot_src,plot_src)
        plot_ms=(time.perf_counter()-t_plot0)*1000
        save_json(out/'optimizer_audit.json',optimizer_logs)
        t_ver0=time.perf_counter()
        writer_stats=bg_writer.stats() if bg_writer is not None else dict(
            poses_produced=poses_produced_sync,poses_written=poses_written_sync,
            poses_unwritten=max(0,poses_produced_sync-poses_written_sync),
            pose_queue_maxsize=0,max_queue_depth=0,put_wait_ms=opt._stat_full([]),
            drain_elapsed_ms=0.0,peak_rss_mb=_process_rss_mb(),writer_stalled=False,
            writer_error=None,overlay_produced=0,overlay_written=0,overlay_dropped=0,
            overlay_queue_maxsize=0,max_overlay_q_depth=0,overlay_error=None,
            preview_emitted=0,preview_dropped=0,preview_errors=0,
        )
        if mode!='realtime':
            writer_stats.update(poses_produced=int(poses_produced_sync),poses_written=int(poses_written_sync),
                                poses_unwritten=int(max(0,poses_produced_sync-poses_written_sync)))
        if (out/'pose_overlay.mp4').exists() and not cancel.is_set() and writer_stats.get('overlay_error') is None and writer_stats.get('overlay_dropped',0)==0:
            check_timeline=[r for r in rows if r['pts'] is not None]
            manifest['overlay_verification']=verify_overlay(out/'pose_overlay.mp4',check_timeline)
        verify_overlay_ms=(time.perf_counter()-t_ver0)*1000
        gaps=[];cur_gap=0;step_xyz=[];step_rot=[];prev_T_m=None;prev_fid_m=None
        for r in final:
            st_f=r.get('pose_status','TRACKING_LOST')
            if st_f=='NOT_PROCESSED':
                prev_T_m=None;prev_fid_m=None
                continue
            if st_f in VALID_POSES and math.isfinite(float(r.get('x_mm',math.nan))):
                if cur_gap>0:gaps.append(cur_gap);cur_gap=0
                Tm=np.eye(4);Tm[:3,:3]=pm.quaternion_to_matrix([float(r[k]) for k in ('qx','qy','qz','qw')]);Tm[:3,3]=[float(r[k]) for k in ('x_mm','y_mm','z_mm')]
                if prev_T_m is not None and prev_fid_m==int(r['frame_id'])-1:
                    step_xyz.append(float(np.linalg.norm(Tm[:3,3]-prev_T_m[:3,3])))
                    step_rot.append(pm.geodesic_angle_deg(Tm[:3,:3],prev_T_m[:3,:3]))
                prev_T_m=Tm;prev_fid_m=int(r['frame_id'])
            else:
                cur_gap+=1;prev_T_m=None;prev_fid_m=None
        if cur_gap>0:gaps.append(cur_gap)
        n_num=sum(bool(r.get('has_numerical_pose',False)) for r in final)
        n_acc=sum(bool(r.get('accepted_intrinsic',False)) for r in final)
        n_rev=sum(r.get('trust_tier')=='REVIEW_REQUIRED_OR_AMBIGUOUS' for r in final)
        n_notp=sum(r.get('pose_status')=='NOT_PROCESSED' for r in final)
        n_lost=sum(r.get('pose_status') not in VALID_POSES and r.get('pose_status')!='NOT_PROCESSED' and r.get('trust_tier')!='REVIEW_REQUIRED_OR_AMBIGUOUS' for r in final)
        run_status='CANCELED' if cancel.is_set() else ('INCOMPLETE' if (writer_stats['poses_unwritten']>0 or writer_stats['writer_stalled']) else 'COMPLETE')
        manifest.update(status=run_status,complete_source=(run_status=='COMPLETE') and (len(timeline)==meta.get('frame_count')),
                        partial_requested=max_frames is not None,source_frames=len(timeline),processed_frames=len(rows),
                        dropped_frame_ids=drop_ids,not_processed_frame_ids=list(drop_ids),not_processed_frames=n_notp,
                        writer_stats=writer_stats,
                        pose_status_counts={st:sum(r['pose_status']==st for r in rows) for st in sorted({r['pose_status'] for r in rows})},
                        final_pose_status_counts={st:sum(r['pose_status']==st for r in final) for st in sorted({r['pose_status'] for r in final})},
                        trust_tier_counts=dict(has_numerical_pose=n_num,accepted_intrinsic=n_acc,review_or_ambiguous=n_rev,lost_processed=n_lost,not_processed=n_notp),
                        offline_uses_future_frames=(mode=='accuracy'),
                        causal_valid_pose_frames=sum(r['pose_status'] in VALID_POSES for r in rows),
                        recovered_vs_causal_frames=recovered_vs_causal,downgraded_vs_causal_frames=downgraded_vs_causal,
                        lost_frame_ids=[int(r['frame_id']) for r in final if r.get('pose_status') not in VALID_POSES and r.get('pose_status')!='NOT_PROCESSED'],
                        gap_stats=dict(count=len(gaps),max_frames=max(gaps,default=0),total_lost_frames=sum(gaps)),
                        pose_step_stats=dict(consecutive_step_xyz_mm=opt._stat_full(step_xyz),consecutive_step_rot_deg=opt._stat_full(step_rot)),
                        review_required_frames=[r['frame_id'] for r in final if r.get('review_status')=='REVIEW_REQUIRED' or r.get('trust_tier')=='REVIEW_REQUIRED_OR_AMBIGUOUS'],
                        interpolation_policy='NONE: missing observations remain NaN',reference_frame_id=proc.ref_fid)
        processed={r['frame_id'] for r in rows};allids={r['frame_id'] for r in timeline if r['frame_id'] is not None}
        if not cancel.is_set() and (processed&set(drop_ids) or processed|set(drop_ids)!=allids):raise ValueError('Processed/drop accounting mismatch')
        manifest['valid_pose_frames']=sum(r['pose_status'] in VALID_POSES for r in final)
        manifest['valid_pose_coverage_source']=manifest['valid_pose_frames']/max(1,len(timeline))
        manifest['valid_pose_coverage_processed']=manifest['valid_pose_frames']/max(1,len(rows))
        manifest['accepted_intrinsic_coverage_source']=n_acc/max(1,len(timeline))
        manifest['numerical_pose_coverage_source']=n_num/max(1,len(timeline))
        manifest['active_loop_elapsed_s']=active_loop_s
        manifest['shutdown_timings_ms']=dict(plot_ms=round(plot_ms,2),verify_overlay_ms=round(verify_overlay_ms,2),
                                             writer_drain_ms=writer_stats.get('drain_elapsed_ms',0.0),
                                             total_shutdown_before_save_ms=round((time.perf_counter()-t_shut0)*1000,2))
        if not rows:manifest['warning']='No frames processed'
        elif not any(r['pose_status'] in VALID_POSES for r in rows):manifest['warning']='NO_VALID_POSE: verify marker visibility, configured IDs and physical layout'
    except Exception as e:
        errors.append(dict(error_type=type(e).__name__,message=str(e)));manifest.update(status='FAILED',error=str(e))
        cancel.set()
        if producer is not None:producer.join(timeout=2.0)
        if bg_writer is not None:
            bg_writer.close(cancel,drain_timeout_s=2.0,flush=False)
            ws=bg_writer.stats()
            if mode!='realtime':
                ws.update(poses_produced=int(poses_produced_sync),poses_written=int(poses_written_sync),
                          poses_unwritten=int(max(0,poses_produced_sync-poses_written_sync)))
            manifest['writer_stats']=ws
        raise
    finally:
        try:
            if not live_file.closed:live_file.flush();live_file.close()
        except Exception as le:
            errors.append(dict(error_type=type(le).__name__,message=f'live_file close error: {le}'))
            if manifest.get('status') in ('RUNNING','COMPLETE'):manifest.update(status='FAILED',error=str(le))
        if writer is not None:
            try:writer.close()
            except Exception as we:
                errors.append(dict(error_type=type(we).__name__,message=f'overlay writer close error: {we}'))
        if 'writer_stats' not in manifest:
            ws=bg_writer.stats() if bg_writer is not None else dict(
                poses_produced=poses_produced_sync,poses_written=poses_written_sync,
                poses_unwritten=max(0,poses_produced_sync-poses_written_sync),
                pose_queue_maxsize=0,max_queue_depth=0,put_wait_ms=opt._stat_full([]),
                drain_elapsed_ms=0.0,peak_rss_mb=_process_rss_mb(),writer_stalled=False,
                writer_error=None,overlay_produced=0,overlay_written=0,overlay_dropped=0,
                overlay_queue_maxsize=0,max_overlay_q_depth=0,overlay_error=None,
                preview_emitted=0,preview_dropped=0,preview_errors=0,
            )
            if mode!='realtime':
                ws.update(poses_produced=int(poses_produced_sync),poses_written=int(poses_written_sync),
                          poses_unwritten=int(max(0,poses_produced_sync-poses_written_sync)))
            manifest['writer_stats']=ws
        t_save0=time.perf_counter()
        save_csv(out/'master_frame_timeline.csv',timeline);save_csv(out/'aruco_detections.csv',detections);save_csv(out/'aruco_corners.csv',corners)
        save_csv(out/'frame_quality_metrics.csv',qualities)
        if not (out/'trajectory_raw.csv').exists():save_csv(out/'trajectory_raw.csv',rows)
        save_json(out/'errors.json',errors)
        after=sha256_file(source);manifest.update(source_sha256_after=after,source_unchanged=after==digest,wall_elapsed_s=time.perf_counter()-started)
        save_csv_sha_ms=(time.perf_counter()-t_save0)*1000
        if after!=digest:manifest.update(status='FAILED',error='Source hash changed during processing')
        manifest['software']={'opencv':cv2.__version__,'numpy':np.__version__,'pyav':av.__version__}
        active_s=manifest.get('active_loop_elapsed_s',manifest['wall_elapsed_s'])
        manifest['performance']={'processed_fps_wall':len(rows)/max(1e-9,manifest['wall_elapsed_s']),
                                 'active_loop_fps':len(rows)/max(1e-9,active_s),
                                 'startup_ms':dict(sha256=round(startup_sha_ms,2),video_loader=round(startup_vl_ms,2),proc_init=round(startup_proc_ms,2),total=round(startup_total_ms,2)),
                                 'shutdown_ms':dict(**manifest.get('shutdown_timings_ms',{}),save_csv_and_hash_ms=round(save_csv_sha_ms,2)),
                                 'writer':manifest.get('writer_stats',{}),
                                 'stage_timings_ms':{
                                     'decode_read':opt._stat_full([r['read_decode_ms'] for r in rows]),
                                     'detect_total':opt._stat_full([r['detect_ms'] for r in rows]),
                                     'native_full':opt._stat_full([r['native_full_ms'] for r in rows]),
                                     'dynamic_roi':opt._stat_full([r['dynamic_roi_ms'] for r in rows]),
                                     'roi_crop':opt._stat_full([r['roi_crop_ms'] for r in rows]),
                                     'clahe':opt._stat_full([r['clahe_ms'] for r in rows]),
                                     'upscale':opt._stat_full([r['upscale_ms'] for r in rows]),
                                     'clahe_detect':opt._stat_full([r['clahe_detect_ms'] for r in rows]),
                                     'soft_fallback':opt._stat_full([r['soft_fallback_ms'] for r in rows]),
                                     'pattern_val':opt._stat_full([r['pattern_val_ms'] for r in rows]),
                                     'flow':opt._stat_full([r['flow_ms'] for r in rows]),
                                     'pnp_pure':opt._stat_full([r['pure_pnp_ms'] for r in rows]),
                                     'pnp_plus_flow':opt._stat_full([r['pnp_ms'] for r in rows]),
                                     'export_overhead':opt._stat_full(export_ms),
                                     'jsonl_flush':opt._stat_full(jsonl_ms),
                                     'obs_async_or_sync':opt._stat_full(async_obs_ms),
                                     'overlay_draw':opt._stat_full(async_ov_draw_ms),
                                     'overlay_x264_enc':opt._stat_full(async_ov_enc_ms),
                                     'ui_preview_resize':opt._stat_full(async_prev_ms),
                                 },
                                 'processing_wall_ms':opt._stat_full([r['processing_wall_ms'] for r in rows]),
                                 'result_age_ms':opt._stat_full([r['result_age_ms'] for r in rows])}
        if manifest.get('status')!='FAILED' and (out/'trajectory_diagnostic.jsonl').exists():
            try:
                save_json(out/'manifest.json',manifest)
                xinfo=export_run_to_xlsx(out,out/'trajectory.xlsx')
                manifest['xlsx_export']=dict(path=str(xinfo['xlsx_path']),rows=xinfo['rows'],accepted_rows=xinfo['accepted_rows'],status=xinfo['status'])
            except Exception as xe:
                errors.append(dict(error_type=type(xe).__name__,message=f'xlsx export error: {xe}'))
                save_json(out/'errors.json',errors)
        if manifest.get('status')=='COMPLETE' and mode=='accuracy' and max_frames is None and _tool_cfg().get('post_stroke_analysis',True):
            try:
                from ..tach_net_muc.stroke_pipeline import run_post_analysis
                manifest['stroke_analysis']=run_post_analysis(out,source,TOOL,progress)
            except Exception as se:
                manifest['stroke_analysis']=dict(status='FAILED',error=f'{type(se).__name__}: {se}')
        save_json(out/'manifest.json',manifest)
        progress(dict(kind='done',output=str(out),manifest=manifest))
    if manifest['status']=='FAILED':raise RuntimeError(manifest.get('error','Failed verification'))
    return out

def _plot_keys(out_file,raw,final,keys,title):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt
    fig,axes=plt.subplots(3,2,figsize=(12,8),layout='constrained')
    for ax,key in zip(axes.flat,keys):
        for rr,label,color in [(raw,'Raw','#999999'),(final,'Final','#17653d')]:
            ax.plot([r['timestamp_s'] for r in rr],[float(r[key]) for r in rr],lw=.8,label=label,color=color)
        ax.set(xlabel='Source timestamp (s)',ylabel=key);ax.grid(alpha=.2)
    axes[0,0].legend();fig.suptitle(title)
    fig.savefig(out_file,dpi=130);plt.close(fig)

def plot_trajectory(out,raw,final,frame_mode='B0'):
    has_b0=any('x_B0_mm' in r for r in final)
    has_rel=any('x_rel_mm' in r for r in final)
    cam_keys=('x_mm','roll_deg','y_mm','pitch_deg','z_mm','yaw_deg')
    if frame_mode=='B0' and (has_b0 or has_rel):
        b0_keys=('x_B0_mm','roll_B0_deg','y_B0_mm','pitch_B0_deg','z_B0_mm','yaw_B0_deg') if has_b0 else ('x_rel_mm','roll_rel_deg','y_rel_mm','pitch_rel_deg','z_rel_mm','yaw_rel_deg')
        if not all(k in final[0] for k in b0_keys):
            _plot_keys(out/'trajectory_xyz_rpy.png',raw,final,cam_keys,'Marker pose in camera frame | PROVISIONAL_CALIBRATION | NaN gaps retained')
            return
        ref_id=next((r.get('reference_frame_id') for r in final if str(r.get('reference_frame_id','')) not in ('','None','NONE')),'?')
        title_b0=f'Marker pose in Initial Pen Frame B0 (ref f{ref_id}) | PROVISIONAL_CALIBRATION | NaN gaps retained'
        _plot_keys(out/'trajectory_xyz_rpy.png',raw,final,b0_keys,title_b0)
        _plot_keys(out/'trajectory_xyz_rpy_B0.png',raw,final,b0_keys,title_b0)
        _plot_keys(out/'trajectory_xyz_rpy_camera.png',raw,final,cam_keys,'Marker pose in camera frame | PROVISIONAL_CALIBRATION | NaN gaps retained')
    else:
        _plot_keys(out/'trajectory_xyz_rpy.png',raw,final,cam_keys,'Marker pose in camera frame | PROVISIONAL_CALIBRATION | NaN gaps retained')

def main():
    p=argparse.ArgumentParser(description='Video → marker XYZ/RPY/quaternion; no hardware control')
    p.add_argument('videos',type=Path,nargs='*');p.add_argument('--input-folder',type=Path)
    p.add_argument('--mode',choices=['accuracy','causal','realtime'],default='accuracy')
    p.add_argument('--opt-stage',choices=['b1','b2','raw'],default='b1')
    p.add_argument('--detector',choices=['sharpness_roi','c2_roi_gated','baseline'],default=None)
    p.add_argument('--output',type=Path,default=TOOL/'outputs');p.add_argument('--geometry',type=Path,default=TOOL/'configs/marker_geometry_24face_transfer_40_47.json')
    p.add_argument('--calibration',type=Path,default=TOOL/'configs/camera_calibration.json');p.add_argument('--max-frames',type=int)
    p.add_argument('--no-overlay',action='store_true');args=p.parse_args()
    videos=list(args.videos)
    if args.input_folder:
        if not args.input_folder.exists():p.error(f'Input folder not found: {args.input_folder}')
        found=sorted(v for v in args.input_folder.iterdir() if v.suffix.lower() in ('.mp4','.mov','.avi','.mkv','.m4v'))
        if not found:p.error(f'Khong tim thay video (.mp4/.mov/.avi/.mkv/.m4v) trong thu muc: {args.input_folder}')
        videos.extend(found)
    if not videos:p.error('Choose videos or --input-folder')
    failures=0
    for v in dict.fromkeys(videos):
        try:
            result=run_video(v,args.output,args.geometry,args.calibration,args.mode,detector=args.detector,max_frames=args.max_frames,render=not args.no_overlay,
                             optimization_stage=args.opt_stage,
                             progress=lambda e:print(json.dumps(strict_json({k:x for k,x in e.items() if k not in ('preview','manifest','row')}),ensure_ascii=True),flush=True) if e['kind']!='frame' else None)
            print(str(result),flush=True)
        except Exception as e:failures+=1;print(f'FAILED: {v.name}: {e}',flush=True)
    return 1 if failures else 0

if __name__=='__main__':raise SystemExit(main())
