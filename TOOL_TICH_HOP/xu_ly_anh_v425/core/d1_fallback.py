"""Independent analytic DH IK/FK + frozen math-only v2_1 planner fallback."""
from pathlib import Path
import json
import hashlib
import numpy as np

def fallback_robot_curve(a,knots,n_per_knot=20):
    from .robot_kinematics import RobotModel,RobotSpec,rpy_deg_to_R
    from . import d1_fallback_plan as rt
    from .d1_curve import _joint_spline
    path=Path(__file__).with_name('d1_fallback_profile.json');p=json.loads(path.read_text('utf-8'))
    spec=RobotSpec(profile_id='V21_FROZEN_FALLBACK',label='Frozen v2_1 offline reference',
        a_mm=tuple(p['A_MM']),d_mm=tuple(p['D_MM']),alpha_deg=tuple(p['ALPHA_DO']),
        q_min_deg=tuple(p['Q_MIN_DO']),q_max_deg=tuple(p['Q_MAX_DO']),q_home_deg=tuple(rt.Q_NHA),
        dh_convention='STANDARD_DH',end_effector_frame_F='T06_PROVISIONAL_TCP',source_sha256=p['source_sha256'])
    model=RobotModel(spec);previous=np.radians(rt.Q_NHA);Q=[]
    for i,(xyz,rpy) in enumerate(zip(knots['P'],knots['RPY'])):
        T=np.eye(4);T[:3,3]=xyz;T[:3,:3]=rpy_deg_to_R(*rpy)
        result=model.ik_candidates(T,q_ref_rad=previous)
        candidates=result.get('candidates',[])
        if not candidates:return dict(status='FALLBACK_IK_FAILED',knots=knots,failed_knot=i,reason=result.get('reason'),metrics=None)
        chosen=min(candidates,key=lambda c:np.linalg.norm(np.asarray(c['q'])-previous))
        q=np.asarray(chosen['q'])
        if Q and np.degrees(np.abs(q-previous)).max()>35:
            return dict(status='FALLBACK_IK_BRANCH_JUMP',knots=knots,failed_knot=i,metrics=None)
        Q.append(q);previous=q
    Q=np.asarray(Q);Tkn=model.fk_batch(Q)
    if np.linalg.norm(Tkn[:,:3,3]-knots['P'],axis=1).max()>.01:
        return dict(status='FALLBACK_IK_FK_VERIFICATION_FAILED',knots=knots,metrics=None)
    info=rt.offline_firmware_info()
    try:plan=rt.plan_auto_cycle(np.degrees(Q),info)
    except Exception as exc:return dict(status='FALLBACK_PLAN_FAILED',knots=knots,error=str(exc),metrics=None)
    spline,tk=_joint_spline(np.degrees(Q),plan,info)
    times=np.r_[np.concatenate([np.linspace(x,y,n_per_knot,endpoint=False) for x,y in zip(tk[:-1],tk[1:])]),tk[-1]]
    iq=np.radians(spline(times));Ti=model.fk_batch(iq)
    actual_times=times+plan['blend'][0]/info['tick']
    profile=rt.D1Profile(plan['pts'],plan['ticks'],plan['blend'],info['tick'])
    pulses=np.asarray([profile.sample(float(t))[0] for t in actual_times]);scale=info['spr']*np.asarray(info['ti'])/360.
    aq=np.radians((pulses-info['home'])/scale+rt.Q_NHA);Tf=model.fk_batch(aq)
    return dict(status='FALLBACK_OFFLINE_ANALYTIC_IK_QUINTIC_LSPB_NOT_PHYSICAL',knots=knots,q_knots_rad=Q,
        knot_times_s=tk,ideal_t_s=times,firmware_t_s=actual_times,ideal_xyz=Ti[:,:3,3],ideal_axis=Ti[:,:3,2],ideal_q_rad=iq,
        xyz=Tf[:,:3,3],axis=Tf[:,:3,2],R=Tf[:,:3,:3],ideal_R=Ti[:,:3,:3],q_rad=aq,fk_knots_xyz=Tkn[:,:3,3],
        phase_times_s=plan['phase_times'],firmware_interpolation=plan['interpolation'],
        provenance={str(path):hashlib.sha256(path.read_bytes()).hexdigest(),
                    'frozen_legacy_DH_source_sha256':p['source_sha256'],'frozen_planner_source_sha256':p['planner_source_sha256']},
        axis_frame='T06_Z_HOLDER_TO_TIP',calibration_status='PROVISIONAL_FROZEN_REFERENCE_NOT_PHYSICAL',source_excel_time_used=False)
