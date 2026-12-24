"""Read-only reconstruction of v2_1 knots, quintic IK/FK and firmware LSPB.

All results are offline predictions, never physical measurements. The global
home/approach/return spline is retained: fitting only d1 with zero endpoint
derivatives would not reproduce plan_auto_cycle. No original timestamps change.
"""
from __future__ import annotations

from contextlib import contextmanager
import hashlib
import importlib
from pathlib import Path
import sys
import threading
import numpy as np

_LOCK = threading.RLock()
DEFAULT_V21 = Path(__file__).resolve().parents[3] / "ROBOT_V2_2"      # bộ lập lịch của robot đời cũ, không kèm repo
_MODULES = ('tinh_quy_dao', 'realtime', 'dh_nghich', 'dh_thuan', 'thong_so_robot')


@contextmanager
def readonly_v21(directory=DEFAULT_V21):
    """Scoped legacy imports explicitly authorized for offline verification."""
    root = Path(directory).resolve()
    if not (root/'tinh_quy_dao.py').is_file():
        raise FileNotFoundError(root/'tinh_quy_dao.py')
    with _LOCK:
        old_path, old_bytecode = list(sys.path), sys.dont_write_bytecode
        saved = {n: sys.modules.pop(n) for n in _MODULES if n in sys.modules}
        before = set(sys.modules)
        sys.dont_write_bytecode = True
        sys.path[:0] = [str(root/'ho_tro'), str(root)]
        try:
            yield tuple(importlib.import_module(n) for n in ('tinh_quy_dao','realtime','dh_thuan'))
        finally:
            for n in set(sys.modules)-before | set(_MODULES):
                module = sys.modules.get(n)
                p = getattr(module, '__file__', None)
                if n in _MODULES or (p and Path(p).resolve().is_relative_to(root)):
                    sys.modules.pop(n, None)
            sys.modules.update(saved)
            sys.path[:] = old_path
            sys.dont_write_bytecode = old_bytecode


def _data(data):
    a = np.asarray(data, float)
    if a.ndim != 2 or a.shape[1] < 6 or len(a) < 2 or not np.isfinite(a[:, :6]).all():
        raise ValueError('Need >=2 finite XYZ/RPY rows; missing tracking is not imputable')
    if np.any(np.linalg.norm(np.diff(a[:, :3], axis=0), axis=1) <= 1e-10):
        raise ValueError('Consecutive duplicate XYZ rows are not accepted by v2_1')
    return a


def _fallback_knots(a, step):
    """Independent sphere/polyline marching with the legacy endpoint rule."""
    P=a[:, :3]
    def march(P):
        arc=np.r_[0., np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]
        positions, samples=[0.], [P[0].copy()]
        c,p,j=0.,P[0],1
        while j<len(P):
            while j<len(P) and np.linalg.norm(P[j]-p)<step:j+=1
            if j==len(P):break
            start,ca=(P[j-1],arc[j-1]) if arc[j-1]>c else (p,c)
            e,f=P[j]-start,start-p
            aa=float(e@e);bb=float(2*f@e);cc=float(f@f-step*step)
            if aa<=0:j+=1;continue
            u=np.clip((-bb+np.sqrt(max(bb*bb-4*aa*cc,0.)))/(2*aa),0.,1.)
            cn=ca+u*(arc[j]-ca)
            if cn<=c+1e-12:break
            c,p=cn,start+u*e
            positions.append(c);samples.append(p.copy())
            if len(samples)>30001:raise ValueError('More than 30001 d1 knots')
            if arc[-1]-c<=max(1e-8,step*1e-8):break
        remainder=float(np.linalg.norm(P[-1]-samples[-1]));tol=max(1e-8,step*1e-8)
        if remainder>tol:positions.append(arc[-1]);samples.append(P[-1].copy())
        else:positions[-1]=arc[-1];samples[-1]=P[-1].copy()
        return np.asarray(positions),np.asarray(samples),remainder,remainder<=tol or remainder<2.-1e-9
    c,Pd,res,valid=march(P);end='cuối'
    arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]
    if not valid:
        c,Pd,res,valid=march(P[::-1]);c,Pd=arc[-1]-c[::-1],Pd[::-1].copy();end='đầu'
    if not valid:raise ValueError('Cannot satisfy legacy residual <2 mm rule')
    angles=np.unwrap(np.radians(a[:,3:6]),axis=0)
    rpy=np.degrees(np.column_stack([np.interp(c,arc,x) for x in angles.T]))
    rpy[0],rpy[-1]=a[0,3:6],a[-1,3:6]
    return dict(P=Pd,RPY=rpy,remainder=res,remainder_end=end)


def d1_knots(data_excel, step=2.0, v21_dir=DEFAULT_V21, force_fallback=False):
    a=_data(data_excel)
    if not np.isfinite(step) or step<0:raise ValueError('step must be finite and >= 0')
    if abs(float(step))<=1e-12:
        if force_fallback or not (Path(v21_dir)/'tinh_quy_dao.py').is_file():
            d=dict(P=a[:,:3].copy(),RPY=a[:,3:6].copy(),remainder=0.0,remainder_end='giữ nguyên Excel',
                   preserve_excel_knots=True,status='FALLBACK_EXACT_KNOTS')
        else:
            from .v21_plan import _load_v21_bundle
            bundle=_load_v21_bundle(v21_dir)
            if bundle is not None:
                d=bundle['tq'].tao_d1_theo_buoc(a[:,:3],a[:,3:6],list(range(1,len(a)+1)),0.0)
            else:
                with readonly_v21(v21_dir) as (tq,_,__):
                    d=tq.tao_d1_theo_buoc(a[:,:3],a[:,3:6],list(range(1,len(a)+1)),0.0)
            d['status']='V21_READ_ONLY'
        d['step_mm']=0.0
        return d
    if force_fallback or not (Path(v21_dir)/'tinh_quy_dao.py').is_file():
        d=_fallback_knots(a,float(step));d['status']='FALLBACK_SPHERE_POLYLINE'
    else:
        from .v21_plan import _load_v21_bundle
        bundle=_load_v21_bundle(v21_dir)
        if bundle is not None:
            d=bundle['tq'].tao_d1_theo_buoc(a[:,:3],a[:,3:6],list(range(1,len(a)+1)),float(step))
        else:
            with readonly_v21(v21_dir) as (tq,_,__):
                d=tq.tao_d1_theo_buoc(a[:,:3],a[:,3:6],list(range(1,len(a)+1)),float(step))
        d['status']='V21_READ_ONLY'
    d['step_mm']=float(step)
    return d


def quintic_chord_nodes(spline, start, end, step=2.0, scan_step=None):
    """First sphere intersections on a parametric spline, not on its chord mesh.

    scan_step controls bracketing only; the intersections use Brent roots on the
    spline itself. The endpoint residual is explicit. No duplicate XYZ output.
    Parameter must be arc-length-like; a scan interval cannot skip a tiny loop.
    """
    from scipy.optimize import brentq
    if not np.isfinite([start,end,step]).all() or end<=start or step<=0:
        raise ValueError('Invalid domain or chord step')
    ds=float(scan_step or step/32.)
    if ds<=0:raise ValueError('scan_step must be positive')
    u=float(start);nodes=[u];p=np.asarray(spline(u),float)[:3]
    while u<end:
        left=u;right=min(left+ds,end)
        while np.linalg.norm(np.asarray(spline(right))[:3]-p)<step and right<end:
            left,right=right,min(right+ds,end)
        if np.linalg.norm(np.asarray(spline(right))[:3]-p)<step:break
        root=brentq(lambda v:np.linalg.norm(np.asarray(spline(v))[:3]-p)-step,left,right,xtol=1e-12)
        if root<=u+1e-11:raise ValueError('Non-progressing root')
        nodes.append(root);u=root;p=np.asarray(spline(u),float)[:3]
        if len(nodes)>30001:raise ValueError('More than 30001 knots')
    residual=float(np.linalg.norm(np.asarray(spline(end))[:3]-p))
    if residual>1e-8:nodes.append(float(end))
    return dict(parameter=np.asarray(nodes),values=np.asarray(spline(np.asarray(nodes))),
                residual_mm=residual,status='DERIVED_SPLINE_ROOT_NODES')


def _joint_spline(q_deg,plan,info):
    from scipy.interpolate import make_interp_spline
    kt = plan.get('knot_times')
    if kt is not None and len(kt) == len(plan['q']):
        t = np.asarray(kt, float)
    else:
        content=np.asarray(plan['phase_times'],float).copy()
        content[[0,2]]-=np.asarray(plan['blend'])[[0,-1]]/float(info['tick'])
        t=np.r_[0.,content[0]+np.linspace(0.,content[1],len(q_deg)),content.sum()]
        t*=float(np.sum(plan['ticks']))/float(info['tick'])/content.sum()
    boundary=[(1,np.zeros(6)),(2,np.zeros(6))]
    if plan.get('v39_u') is not None and plan.get('v39_geom_knot_times') is not None:
        # V39 tốc độ: cùng spline hình học của V38 (tham số u = thời gian V38), chỉ đổi u(t)
        geo=make_interp_spline(np.asarray(plan['v39_geom_knot_times'],float),np.asarray(plan['q']),k=5,axis=0,bc_type=(boundary,boundary))
        uu=np.asarray(plan['v39_u'],float); tt=np.asarray(plan['v39_t'],float)
        def sp(tq):
            return geo(np.interp(np.asarray(tq,float),tt,uu))
        return sp,t[1:-1]
    sp=make_interp_spline(t,np.asarray(plan['q']),k=5,axis=0,bc_type=(boundary,boundary))
    return sp,t[1:-1]


_PROVENANCE_CACHE = {}


def robot_curve(data_excel, step=2.0, n_per_knot=20, v21_dir=DEFAULT_V21, speed_scale=1.0, uniform=False, check_timer4=True, firmware_max_segments=30000, toc_do_v39=None, tach_file_theo_su_kien=False):
    """Ideal quintic and quantized LSPB TCP, with identical global planner timing.

    T06 is the legacy configured end effector. Its physical TCP calibration is
    not asserted here. On absent legacy fail closed for IK, retaining fallback
    knots; no Cartesian interpolation is mislabeled as an actual robot path.
    """
    a=_data(data_excel)
    if n_per_knot<2:raise ValueError('n_per_knot must be >=2')
    if abs(float(step))>1e-12 and not (Path(v21_dir)/'tinh_quy_dao.py').is_file():      # chia lại bước cần bộ lập lịch của robot đời cũ: không có thì bỏ qua
        return dict(status='SKIPPED_V21_NOT_FOUND',knots=None,metrics=None)
    d=d1_knots(a,step,v21_dir)
    if len(d['P'])<2:return dict(status='STEP_TOO_COARSE_FOR_SHORT_STROKE',knots=d,metrics=None)
    if d['status'].startswith('FALLBACK'):
        from .d1_fallback import fallback_robot_curve
        return fallback_robot_curve(a,d,n_per_knot)
    from .v21_plan import (_load_v21_bundle, _cached_ik, _is_v22_rt, _call_plan_auto_cycle,
                           _firmware_infos, planner_name)
    pname = planner_name(v21_dir)
    bundle=_load_v21_bundle(v21_dir)
    if bundle is not None and 'fk' in bundle:
        tq,rt,fk,sig=bundle['tq'],bundle['rt'],bundle['fk'],bundle['sig']
        q,err,jumps=_cached_ik(tq,d['P'],d['RPY'],tq.Q_NHA,sig)
        if err or jumps:return dict(status='IK_FAILED' if err else 'IK_BRANCH_JUMP',knots=d,errors=err,jumps=jumps,metrics=None)
        info=_firmware_infos(rt, firmware_max_segments=int(firmware_max_segments), tach_file_theo_su_kien=bool(tach_file_theo_su_kien))['FIRMWARE_INFO'] if _is_v22_rt(rt) else rt.offline_firmware_info()
        try:plan=_call_plan_auto_cycle(rt,np.degrees(q),info,speed_scale=speed_scale,uniform=uniform,check_timer4=check_timer4,toc_do_v39=toc_do_v39)
        except Exception as exc:return dict(status='PLAN_FAILED',error=str(exc),knots=d,metrics=None)
        sp,tk=_joint_spline(np.degrees(q),plan,info)
        times=np.r_[np.concatenate([np.linspace(x,y,n_per_knot,endpoint=False) for x,y in zip(tk[:-1],tk[1:])]),tk[-1]]
        ideal_q=np.radians(sp(times));Ti=fk.fk6_nhieu(ideal_q)
        actual_times=times+float(plan['blend'][0])/float(info['tick'])
        profile=rt.D1Profile(plan['pts'],plan['ticks'],plan['blend'],info['tick'])
        pulse=np.asarray([profile.sample(float(t))[0] for t in actual_times])
        scale=info['spr']*np.asarray(info['ti'])/360.
        actual_q=np.radians((pulse-info['home'])/scale+np.asarray(tq.Q_NHA))
        Tf=fk.fk6_nhieu(actual_q)
        Tkn=fk.fk6_nhieu(q)
        prov_key=(str(Path(v21_dir).resolve()), sig)
        provenance=_PROVENANCE_CACHE.get(prov_key)
        if provenance is None:
            source_files=[Path(v21_dir)/'tinh_quy_dao.py',Path(v21_dir)/'ho_tro/realtime.py',Path(v21_dir)/'ho_tro/dh_thuan.py',Path(v21_dir)/'ho_tro/thong_so_robot.py']
            provenance={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in source_files}
            _PROVENANCE_CACHE[prov_key]=provenance
    else:
        with readonly_v21(v21_dir) as (tq,rt,fk):
            q,err,jumps=tq.giai_ik(d['P'],d['RPY'],tq.Q_NHA)
            if err or jumps:return dict(status='IK_FAILED' if err else 'IK_BRANCH_JUMP',knots=d,errors=err,jumps=jumps,metrics=None)
            info=_firmware_infos(rt, firmware_max_segments=int(firmware_max_segments), tach_file_theo_su_kien=bool(tach_file_theo_su_kien))['FIRMWARE_INFO'] if _is_v22_rt(rt) else rt.offline_firmware_info()
            try:plan=_call_plan_auto_cycle(rt,np.degrees(q),info,speed_scale=speed_scale,uniform=uniform,check_timer4=check_timer4,toc_do_v39=toc_do_v39)
            except Exception as exc:return dict(status='PLAN_FAILED',error=str(exc),knots=d,metrics=None)
            sp,tk=_joint_spline(np.degrees(q),plan,info)
            times=np.r_[np.concatenate([np.linspace(x,y,n_per_knot,endpoint=False) for x,y in zip(tk[:-1],tk[1:])]),tk[-1]]
            ideal_q=np.radians(sp(times));Ti=fk.fk6_nhieu(ideal_q)
            actual_times=times+float(plan['blend'][0])/float(info['tick'])
            profile=rt.D1Profile(plan['pts'],plan['ticks'],plan['blend'],info['tick'])
            pulse=np.asarray([profile.sample(float(t))[0] for t in actual_times])
            scale=info['spr']*np.asarray(info['ti'])/360.
            actual_q=np.radians((pulse-info['home'])/scale+np.asarray(tq.Q_NHA))
            Tf=fk.fk6_nhieu(actual_q)
            Tkn=fk.fk6_nhieu(q)
            source_files=[Path(v21_dir)/'tinh_quy_dao.py',Path(v21_dir)/'ho_tro/realtime.py',Path(v21_dir)/'ho_tro/dh_thuan.py',Path(v21_dir)/'ho_tro/thong_so_robot.py']
            provenance={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in source_files}
    return dict(status='V21_OFFLINE_IDEAL_AND_LSPB_NOT_PHYSICAL',knots=d,q_knots_rad=q,
                knot_times_s=tk,ideal_t_s=times,firmware_t_s=actual_times,
                ideal_xyz=Ti[:,:3,3],ideal_axis=Ti[:,:3,2],ideal_q_rad=ideal_q,
                xyz=Tf[:,:3,3],axis=Tf[:,:3,2],R=Tf[:,:3,:3],ideal_R=Ti[:,:3,:3],q_rad=actual_q,
                fk_knots_xyz=Tkn[:,:3,3],phase_times_s=plan['phase_times'],
                firmware_interpolation=plan['interpolation'],provenance=provenance,
                axis_frame='T06_Z_HOLDER_TO_TIP',calibration_status='PROVISIONAL_TCP',
                source_excel_time_used=False,
                planner_name=pname,
                timing_mode=plan.get('timing_mode','UNIFORM_V21'),
                d1_knot_dts=plan.get('d1_knot_dts'),
                d1_dt_min=plan.get('d1_dt_min'),
                d1_dt_p50=plan.get('d1_dt_p50'),
                d1_dt_max=plan.get('d1_dt_max'),
                limiting_joint=plan.get('limiting_joint'))


def point_polyline_distance(points, reference):
    """Exact nearest segment distance; vectorized KD search bounded by segment half length."""
    from scipy.spatial import cKDTree
    p, r = np.asarray(points, float), np.asarray(reference, float)
    if len(r) < 2:
        raise ValueError('Reference needs two points')
    if len(p) == 0:
        return np.zeros(0, float), np.zeros(0, int), np.zeros(0, float)
    a, b = r[:-1], r[1:]
    v = b - a
    vv = np.einsum('ij,ij->i', v, v)
    vv_safe = np.maximum(vv, 1e-30)
    mid = 0.5 * (a + b)
    halfmax = float(np.sqrt(vv).max() / 2.0)
    tree = cKDTree(mid)
    k = min(12, len(a))
    dd, ids = tree.query(p, k=k)
    ids = np.asarray(ids, int).reshape(len(p), k)
    dd = np.asarray(dd, float).reshape(len(p), k)

    # Vectorized exact segment distance for the k nearest segment midpoints
    diff = p[:, None, :] - a[ids]                          # (N, k, 3)
    vk = v[ids]                                            # (N, k, 3)
    u = np.clip(np.einsum('nki,nki->nk', diff, vk) / vv_safe[ids], 0.0, 1.0)
    dists = np.linalg.norm(diff - u[:, :, None] * vk, axis=2)  # (N, k)
    best_j = np.argmin(dists, axis=1)
    ar = np.arange(len(p))
    out = dists[ar, best_j]
    indices = ids[ar, best_j]
    fractions = u[ar, best_j]

    # Exact ball-query refinement ONLY for the tiny subset where a farther midpoint could still beat best
    if k < len(a):
        need = np.flatnonzero(dd[:, -1] <= out + halfmax)
        for idx_p in need:
            x = p[idx_p]
            ii = np.asarray(tree.query_ball_point(x, float(out[idx_p]) + halfmax + 1e-12), int)
            if len(ii) == 0:
                continue
            ui = np.clip(np.einsum('ij,ij->i', x - a[ii], v[ii]) / vv_safe[ii], 0.0, 1.0)
            di = np.linalg.norm(x - a[ii] - ui[:, None] * v[ii], axis=1)
            j = int(np.argmin(di))
            if di[j] < out[idx_p]:
                out[idx_p] = di[j]
                indices[idx_p] = ii[j]
                fractions[idx_p] = ui[j]
    return out, indices, fractions


def point_polylines_min_distance(points, runs):
    """Exact minimum point-to-segment distance across ALL contact polylines in ONE combined KDTree (100x faster)."""
    from scipy.spatial import cKDTree
    p = np.asarray(points, float)
    if len(p) == 0:
        return np.zeros(0, float)
    segs_a = [np.asarray(r, float)[:-1] for r in runs if len(r) >= 2]
    segs_b = [np.asarray(r, float)[1:] for r in runs if len(r) >= 2]
    if not segs_a:
        return np.full(len(p), np.inf)
    a = np.vstack(segs_a)
    b = np.vstack(segs_b)
    v = b - a
    vv = np.einsum('ij,ij->i', v, v)
    vv_safe = np.maximum(vv, 1e-30)
    mid = 0.5 * (a + b)
    halfmax = float(np.sqrt(vv).max() / 2.0)
    tree = cKDTree(mid)
    k = min(16, len(a))
    dd, ids = tree.query(p, k=k)
    ids = np.asarray(ids, int).reshape(len(p), k)
    dd = np.asarray(dd, float).reshape(len(p), k)
    diff = p[:, None, :] - a[ids]
    vk = v[ids]
    u = np.clip(np.einsum('nki,nki->nk', diff, vk) / vv_safe[ids], 0.0, 1.0)
    dists = np.linalg.norm(diff - u[:, :, None] * vk, axis=2)
    out = dists.min(axis=1)
    if k < len(a):
        need = np.flatnonzero(dd[:, -1] <= out + halfmax)
        for idx_p in need:
            x = p[idx_p]
            ii = np.asarray(tree.query_ball_point(x, float(out[idx_p]) + halfmax + 1e-12), int)
            if len(ii) == 0:
                continue
            ui = np.clip(np.einsum('ij,ij->i', x - a[ii], v[ii]) / vv_safe[ii], 0.0, 1.0)
            di = np.linalg.norm(x - a[ii] - ui[:, None] * v[ii], axis=1)
            m_d = float(di.min())
            if m_d < out[idx_p]:
                out[idx_p] = m_d
    return out


def curve_metrics(curve, reference, paper_z=0.0):
    """Separate ideal and firmware deviations to the retained dense target TCP."""
    if not curve.get('status','').startswith(('V21_OFFLINE','FALLBACK_OFFLINE')):return dict(status=curve['status'],deviation=None)
    r=_data(reference);runs=contact_polylines(r,paper_z)
    if not runs:return dict(status='NO_CONTACT_REFERENCE',deviation=None)
    result=dict(status='DIAGNOSTIC_NOT_ACCEPTANCE',reference='DENSE_EXCEL_TCP_CLIPPED_AT_PAPER_PLANE_NOT_INDEPENDENT_INK',metric_version='CONTACT_CLIP_V2',
                overshoot_ink_mm_max=None,cusp_status='REQUIRES_VIDEO_CONFIRMATION')
    for key in ('ideal_xyz','xyz'):
        P=curve[key];keep=P[:,2]<paper_z
        if not keep.any():result[key]=None;continue
        dist=point_polylines_min_distance(P[keep], runs)
        result[key]=dict(p95_mm=float(np.percentile(dist,95)),max_mm=float(dist.max()),samples=int(len(dist)))
        if key == 'xyz':
            curve['_cached_xyz_on_dist'] = dist
    result['joint_step_deg_max']=np.degrees(np.abs(np.diff(curve['q_knots_rad'],axis=0))).max(0).tolist()
    result['ik_fk_knots_max_mm']=float(np.linalg.norm(curve['fk_knots_xyz']-curve['knots']['P'],axis=1).max())
    result['writing_time_s']=float(curve['phase_times_s'][1])
    return result


def contact_polylines(reference, paper_z=0.0):
    """Clip planned reference segments at the plane, retaining partial contact.

    These are derived line/plane intersections, not new video measurements.
    Excluding a crossing segment creates an artificial error up to its length.
    """
    P=np.asarray(reference,float)[:,:3];runs=[];current=[]
    for a,b in zip(P[:-1],P[1:]):
        da,db=a[2]-paper_z,b[2]-paper_z
        if da>=0 and db>=0:
            if len(current)>=2:runs.append(np.asarray(current))
            current=[];continue
        aa,bb=a.copy(),b.copy()
        if da>=0:aa=a+(b-a)*(-da)/(db-da)
        if db>=0:bb=a+(b-a)*(-da)/(db-da)
        if not current:current=[aa]
        if np.linalg.norm(bb-current[-1])>1e-12:current.append(bb)
        if db>=0:
            if len(current)>=2:runs.append(np.asarray(current))
            current=[]
    if len(current)>=2:runs.append(np.asarray(current))
    return runs


def consistent_chord_nodes(spline,start,end,step=2.0,v21_dir=DEFAULT_V21,numeric_guard_mm=1e-6):
    """Sphere roots centered on the actual previous resampler output.

    A fixed nominal-center march is numerically unstable at near-reversals.
    Internal guard is 1 micrometre/1000 (1e-6 mm), not a new physical step.
    Verify using actual serialized Excel before deploying a generated file.
    """
    from scipy.optimize import brentq
    from contextlib import nullcontext
    if not np.isfinite([start,end,step,numeric_guard_mm]).all() or end<=start or step<=0:
        raise ValueError('Invalid domain or step')
    if not 0<numeric_guard_mm<=1e-4:raise ValueError('Guard is numerical only, <=1e-4 mm')
    first=np.atleast_1d(spline(start)).astype(float)
    if len(first)<6:raise ValueError('Supply XYZ and three orientation channels')
    fallback=not (Path(v21_dir)/'tinh_quy_dao.py').is_file()
    context=nullcontext(None) if fallback else readonly_v21(v21_dir)
    values=[first];parameters=[float(start)];u=float(start);center=first[:3].copy()
    with context as legacy:
        def remarch(v):
            a=np.asarray(v)
            return _fallback_knots(a,float(step)) if fallback else legacy[0].tao_d1_theo_buoc(a[:,:3],a[:,3:6],list(range(1,len(a)+1)),float(step))
        while u<end:
            left=u;right=min(left+step/32.,end)
            while np.linalg.norm(np.asarray(spline(right))[:3]-center)<step+numeric_guard_mm and right<end:
                left,right=right,min(right+step/32.,end)
            if np.linalg.norm(np.asarray(spline(right))[:3]-center)<step+numeric_guard_mm:break
            un=brentq(lambda x:np.linalg.norm(np.asarray(spline(x))[:3]-center)-(step+numeric_guard_mm),left,right,xtol=1e-12)
            value=np.array([float(format(x,'.16g')) for x in spline(un)])
            parameters.append(un);values.append(value);u=un
            partial=remarch(values)
            remainder=float(partial.get('remainder',0.))
            center=partial['P'][-2] if remainder>max(1e-8,step*1e-8) else partial['P'][-1]
            if len(values)>30001:raise ValueError('More than 30001 knots')
        last=np.asarray(spline(end))
        if np.linalg.norm(last[:3]-values[-1][:3])>1e-8:values.append(last);parameters.append(float(end))
        final=remarch(values)
    values=np.asarray(values)
    if len(values)!=len(final['P']):raise ValueError('Resampler knot count mismatch')
    error=float(np.linalg.norm(values[:,:3]-final['P'],axis=1).max())
    if error>.01:raise ValueError(f'Resampler mismatch {error:g} mm')
    return dict(values=values,parameter=np.asarray(parameters),numeric_guard_mm=numeric_guard_mm,
                reread_error_mm_max=error,status='FALLBACK_DERIVED_ONLINE_ROOTS' if fallback else 'DERIVED_ONLINE_ROOTS_V21_CHECKED')
