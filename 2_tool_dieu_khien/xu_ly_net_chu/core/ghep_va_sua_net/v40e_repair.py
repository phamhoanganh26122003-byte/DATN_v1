"""V40E repair candidates: reference-ordered traversal, final-path widths retained.
Diagnostic/model synthesis only. No tracking edits, skeleton snapping or hardware I/O.
"""
from __future__ import annotations
import itertools
import numpy as np
from scipy.spatial import cKDTree
from scipy.ndimage import distance_transform_edt

def trajectory_runs(tr, width_from_press):
    P,A,on=np.asarray(tr['P']),np.asarray(tr['A']),np.asarray(tr['on'],bool)
    hit=P[:,:2]-A[:,:2]*(P[:,2]/np.maximum(A[:,2],.2))[:,None]
    idx=np.flatnonzero(on)
    groups=np.split(idx,np.where(np.diff(idx)>1)[0]+1) if len(idx) else []
    return [dict(xy=hit[g].copy(),r=width_from_press(P[g,2])*.5) for g in groups if len(g)>1]

def repair_run_candidates(tr, refs, mask, ppm, width_from_press, rmax, corridor_mm=None):
    """All source pieces retained; propose short in-ink joins and reference anchors.
    Ranking is a proposal heuristic; the caller runs the unchanged exact audit gate.
    No per-letter rules. Disconnected joins are rejected explicitly.
    """
    import cv2
    from .v40_direct_ref import _shortest_path_in_ink, _resample_poly
    from ..tach_net_muc.stroke_reference import _stroke_topology_check
    ink=np.asarray(mask)>0; H,W=ink.shape
    dist=cv2.distanceTransform(ink.astype('uint8'),cv2.DIST_L2,cv2.DIST_MASK_PRECISE)/ppm
    near=distance_transform_edt(~ink,return_distances=False,return_indices=True)
    _,labels=cv2.connectedComponents(ink.astype('uint8'),connectivity=8)
    refs=[np.asarray(q,float) for q in refs]
    pieces=trajectory_runs(tr,width_from_press)
    if not pieces:return []
    trees=[cKDTree(q) for q in refs]
    assigned=[[] for _ in refs]
    for piece in pieces:
        costs=[float(np.mean(t.query(piece['xy'])[0])) for t in trees]
        assigned[int(np.argmin(costs))].append(piece)
    if any(not group for group in assigned):return []
    def uv(p):return np.clip(np.round(np.asarray(p)*ppm).astype(int),[0,0],[W-1,H-1])
    def anchor(q):
        x,y=uv(q);p=np.asarray(q,float).copy()
        if not ink[y,x]:p=np.array([near[1,y,x],near[0,y,x]],float)/ppm
        return p if np.linalg.norm(p-q)<=4.5 else None
    corridor=ink
    if corridor_mm is not None:
        ref_raster=np.ones((H,W),np.uint8)
        for q in refs:cv2.polylines(ref_raster,[np.round(q*ppm).astype(np.int32)],False,0,1)
        corridor=ink & (cv2.distanceTransform(ref_raster,cv2.DIST_L2,cv2.DIST_MASK_PRECISE)<=float(corridor_mm)*ppm)
    path_cache={}
    def join(a,b):
        if np.linalg.norm(a-b)<1e-5:return np.asarray([a,b])
        ua,va=uv(a);ub,vb=uv(b)
        if not ink[va,ua] or not ink[vb,ub] or labels[va,ua]!=labels[vb,ub]:return None
        key=tuple(np.round(np.r_[a,b],4))
        if key not in path_cache:
            path_cache[key]=_shortest_path_in_ink(a,b,corridor,dist*ppm,ppm,margin_mm=max(12.,float(np.linalg.norm(a-b))*.6))
        return path_cache[key]
    solutions=[]
    for qi,(Q,group) in enumerate(zip(refs,assigned)):
        start,end=anchor(Q[0]),anchor(Q[-1])
        if start is None or end is None:return []
        k=len(group)
        if k>5:return []
        def tolerance_anchor(q,p):
            delta=p-q;norm=float(np.linalg.norm(delta))
            if norm<=4.6:return p.copy()
            return anchor(q+delta*(4.5/max(norm,1e-9)))
        opts=[]
        for perm in itertools.permutations(range(k)):
            for reverse in itertools.product((False,True),repeat=k):
                seq=[dict(xy=group[j]['xy'][::-1] if rev else group[j]['xy'],r=group[j]['r'][::-1] if rev else group[j]['r']) for j,rev in zip(perm,reverse)]
                gaps=np.r_[np.linalg.norm(start-seq[0]['xy'][0]),[np.linalg.norm(seq[j]['xy'][-1]-seq[j+1]['xy'][0]) for j in range(k-1)],np.linalg.norm(seq[-1]['xy'][-1]-end)]
                # Cheap monotonicity proxy only for pruning, never used as the pass criterion.
                Qsample=Q[np.linspace(0,len(Q)-1,min(len(Q),200)).astype(int)]
                tQ=cKDTree(Qsample)
                pcat=np.vstack([s['xy'][::max(1,len(s['xy'])//32)] for s in seq])
                par=tQ.query(pcat)[1]
                back=float(np.maximum(-np.diff(par),0).sum())/max(len(Qsample),1)
                opts.append((float(gaps.sum())+20.*back,seq))
        opts.sort(key=lambda x:x[0]); good=[]
        for cost,seq in opts[:8]:
            start=tolerance_anchor(Q[0],seq[0]['xy'][0]);end=tolerance_anchor(Q[-1],seq[-1]['xy'][-1])
            if start is None or end is None or np.linalg.norm(start-Q[0])>4.9 or np.linalg.norm(end-Q[-1])>4.9:continue
            start_r=seq[0]['r'][0] if np.linalg.norm(start-seq[0]['xy'][0])<1e-5 else float(np.minimum(dist[tuple(uv(start)[::-1])],rmax))
            xy=[start[None,:]];r=[np.array([start_r])]
            valid=True
            for item in seq+[dict(xy=end[None,:],r=np.array([float(np.minimum(dist[tuple(uv(end)[::-1])],rmax))]))]:
                bridge=join(xy[-1][-1],item['xy'][0])
                if bridge is None:valid=False;break
                if len(bridge)>2:
                    puv=uv(bridge[1:-1]);br=np.clip(dist[puv[:,1],puv[:,0]],.5,rmax)
                    # Radius through a connector is separate from the retained source widths.
                    xy.append(bridge[1:-1]);r.append(br)
                xy.append(item['xy']);r.append(item['r'])
            if not valid:continue
            P=np.vstack(xy);R=np.concatenate(r);keep=np.r_[True,np.linalg.norm(np.diff(P,axis=0),axis=1)>1e-5];P,R=P[keep],R[keep]
            is_loop=np.linalg.norm(Q[-1]-Q[0])<10 and np.linalg.norm(np.diff(Q,axis=0),axis=1).sum()>40
            rho,direction=_stroke_topology_check(P,Q,is_closed_loop=bool(is_loop))
            good.append(((bool(direction and rho>=.9),rho,-cost),dict(xy=P,r=R,reference_stroke=qi+1,span=None)))
        # General near-closed traversal: cut at the reference start and choose the
        # end on up to two turns by reference arc length, never by a letter name.
        if k == 1:
            P0,R0=group[0]['xy'],group[0]['r']
            L0=float(np.linalg.norm(np.diff(P0,axis=0),axis=1).sum())
            Lq=float(np.linalg.norm(np.diff(Q,axis=0),axis=1).sum())
            area=lambda p:.5*float(np.sum(p[:,0]*np.roll(p[:,1],-1)-np.roll(p[:,0],-1)*p[:,1]))
            if np.linalg.norm(P0[-1]-P0[0])<20 and abs(area(P0))>200 and abs(area(Q))>200 and .7<Lq/max(L0,1e-9)<1.6:
                closing=join(P0[-1],P0[0])
                if closing is not None:
                    puv=uv(closing[1:-1]);rr=np.clip(dist[puv[:,1],puv[:,0]],.5,rmax)
                    ring=np.vstack([P0,closing[1:-1]]);radius=np.r_[R0,rr]
                    for rev in (False,True):
                        pp=ring[::-1] if rev else ring;rr=radius[::-1] if rev else radius
                        j0=int(np.argmin(np.linalg.norm(pp-Q[0],axis=1)))
                        pp=np.vstack([pp[j0:],pp[:j0]]);rr=np.r_[rr[j0:],rr[:j0]]
                        twice=np.vstack([pp,pp,pp[:1]]);rr2=np.r_[rr,rr,rr[:1]]
                        ss=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(twice,axis=0),axis=1))]
                        cand=np.flatnonzero((ss>=.7*Lq)&(ss<=1.3*Lq))
                        endcost=np.linalg.norm(twice[cand]-Q[-1],axis=1)+.04*np.abs(ss[cand]-Lq)
                        ranked=cand[np.argsort(endcost)]
                        accepted_s=[]
                        for j1 in ranked:
                            if any(abs(ss[j1]-s1)<8 for s1 in accepted_s):continue
                            accepted_s.append(float(ss[j1]))
                            P,R=twice[:j1+1].copy(),rr2[:j1+1].copy()
                            rho,direction=_stroke_topology_check(P,Q,is_closed_loop=bool(np.linalg.norm(Q[-1]-Q[0])<10))
                            cost=abs(float(ss[j1])-Lq)+float(np.linalg.norm(P[-1]-Q[-1]))
                            good.append(((bool(direction and rho>=.9),rho,-cost),dict(xy=P,r=R,reference_stroke=qi+1,span=None)))
                            if len(accepted_s)>=3:break
        good.sort(key=lambda x:x[0],reverse=True)
        if not good:return []
        solutions.append([v[1] for v in good[:2]])
    # Two globally ranked traversals, avoiding combinatorial growth.
    return [[ss[min(i,len(ss)-1)] for ss in solutions] for i in range(2)]

def pressure_refit_candidates(tr,mask,ppm,width_from_press,press_from_width,zmin,zmax):
    """Width-only proposals on a final trajectory; original endpoints/axes retained."""
    from ..tach_net_muc.skeleton_path import optimize_widths_knots
    P,A,on=np.asarray(tr['P']),np.asarray(tr['A']),np.asarray(tr['on'],bool)
    hit=P[:,:2]-A[:,:2]*(P[:,2]/np.maximum(A[:,2],.2))[:,None]
    idx=np.flatnonzero(on);groups=np.split(idx,np.where(np.diff(idx)>1)[0]+1) if len(idx) else []
    if not groups:return []
    rr,rep=optimize_widths_knots([hit[g] for g in groups],[width_from_press(P[g,2])*.5 for g in groups],mask,ppm,ratio=1.,knot_mm=1.5,max_step_px=2,max_expand_mm=1.,max_expand_frac=.2,r_max_mm=float(width_from_press(np.array([zmax]))[0])*.5,max_iter=8)
    out=[]
    for alpha in (.25,.5,1.):
        z=P[:,2].copy()
        for g,r in zip(groups,rr):
            s=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(hit[g],axis=0),axis=1))]
            taper=np.clip(np.minimum(s,s[-1]-s)/3.,0,1);w0=width_from_press(P[g,2])
            # V40D2 general safety rule: Z after refit MUST NOT be deeper than pre-refit Z at the same point.
            z[g]=np.minimum(np.clip(press_from_width(w0+alpha*taper*(2*r-w0)),zmin,zmax),P[g,2]);z[g[[0,-1]]]=P[g[[0,-1]],2]
        if bool(np.any(z[on]>P[on,2]+1e-6)) or bool(np.any(z[on]>zmax+1e-6)):
            continue
        pp=P.copy();pp[:,2]=z;pp[:,:2]=hit+A[:,:2]*(z/np.maximum(A[:,2],.2))[:,None]
        dt=np.diff(tr['t'])*np.maximum(1.,np.linalg.norm(np.diff(pp,axis=0),axis=1)/np.maximum(np.linalg.norm(np.diff(P,axis=0),axis=1),1e-9))
        out.append(dict(tr,P=pp,press=np.where(on,z,np.nan),t=float(tr['t'][0])+np.r_[0.,np.cumsum(dt)],pressure_refit=dict(alpha=alpha,**rep)))
    return out


def strip_unsupported_spurs_v41(runs, refs, mask, ppm=4.0, max_unsup_mm=2.0):
    """V41 A1 general rule: remove contiguous dead-end out-and-back spurs (> max_unsup_mm)
    that are NOT near a reference turnaround/cusp. Preserves retained widths and endpoints."""
    import cv2
    from .v40e_quality import _backtracks, _reference_turnaround_zones
    from .v40_direct_ref import _shortest_path_in_ink

    ink = np.asarray(mask) > 0
    H, W = ink.shape
    dist = cv2.distanceTransform(ink.astype("uint8"), cv2.DIST_L2, cv2.DIST_MASK_PRECISE) / ppm
    turn_pts = _reference_turnaround_zones(refs or [], ppm=ppm)
    turn_tree = cKDTree(turn_pts) if len(turn_pts) else None

    out_runs = []
    changed_any = False
    for run in runs:
        P = np.asarray(run["xy"], float).copy()
        R = np.asarray(run["r"], float).copy()
        if len(P) < 10:
            out_runs.append(dict(run))
            continue
        for _ in range(6):
            keep = np.r_[True, np.linalg.norm(np.diff(P, axis=0), axis=1) > 1e-6]
            P, R = P[keep], R[keep]
            if len(P) < 10:
                break
            s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
            ss = np.linspace(0.0, s[-1], max(2, int(np.ceil(s[-1] / 0.25)) + 1))
            Pr = np.c_[np.interp(ss, s, P[:, 0]), np.interp(ss, s, P[:, 1])]
            Rr = np.interp(ss, s, R)
            evs = _backtracks(Pr, tol=0.75)
            # Pick worst unsupported contiguous dead-end spur (> max_unsup_mm)
            victim = None
            for ev in evs:
                ret = float(ev["return_mm"])
                tot = float(ev["total_mm"])
                if tot > 3.0 * ret + 8.0:
                    continue
                spur_len = 2.0 * ret
                if spur_len <= max_unsup_mm:
                    continue
                if turn_tree is not None:
                    d_t = float(turn_tree.query(np.asarray(ev["center"], float))[0])
                    if d_t <= max(8.5, 0.5 * spur_len + 4.0):
                        continue
                if victim is None or spur_len > victim[0]:
                    victim = (spur_len, int(ev["start_index"]), int(ev["end_index"]))
            if victim is None:
                break
            _, lo, hi = victim
            # Never erase > 35% of the entire stroke
            if (hi - lo) >= 0.35 * len(Pr):
                break
            a_pt, b_pt = Pr[lo], Pr[hi]
            br = _shortest_path_in_ink(a_pt, b_pt, ink, dist * ppm, ppm, margin_mm=max(8.0, float(np.linalg.norm(b_pt - a_pt)) + 4.0))
            if br is None or len(br) < 2:
                break
            uv_b = np.clip(np.round(br * ppm).astype(int), [0, 0], [W - 1, H - 1])
            r_b = np.minimum(np.maximum(dist[uv_b[:, 1], uv_b[:, 0]], 0.5), float(max(Rr[lo], Rr[hi])))
            if len(br) > 2:
                P = np.vstack([Pr[:lo + 1], br[1:-1], Pr[hi:]])
                R = np.r_[Rr[:lo + 1], r_b[1:-1], Rr[hi:]]
            else:
                P = np.vstack([Pr[:lo + 1], Pr[hi:]])
                R = np.r_[Rr[:lo + 1], Rr[hi:]]
            changed_any = True
        out_runs.append(dict(run, xy=P, r=R))
    return out_runs, changed_any


def trim_edge_spurs_v41(tr, refs, mask, ppm, width_from_press, press_from_width, zmin, zmax,
                        max_edge_mm=0.72, min_d_in_mm=0.68):
    """V41 A1 general non-deepening brush-edge trim:
    1) Pull thin stroke tips & edge-hugging points gently inward (only where d_in < min_d_in_mm,
       keeping endpoints within se <= 4.7 mm of refs and step <= 0.5 mm inside ink).
    2) Cap brush radius r <= d_in + max_edge_mm (so quantized 4 px/mm disk stays <= 1.00 mm outside ink),
       STRICTLY enforcing z_after <= z_before at every point (NEVER deepens Z!).
    """
    import cv2
    ink = np.asarray(mask) > 0
    H, W = ink.shape
    dist_in = cv2.distanceTransform(ink.astype("uint8"), cv2.DIST_L2, cv2.DIST_MASK_PRECISE) / ppm
    gy, gx = np.gradient(dist_in)

    P0 = np.asarray(tr["P"], float)
    A0 = np.asarray(tr["A"], float)
    on = np.asarray(tr["on"], bool)
    hit0 = P0[:, :2] - A0[:, :2] * (P0[:, 2] / np.maximum(A0[:, 2], 0.2))[:, None]
    hit = hit0.copy()
    zz = P0[:, 2].copy()

    idx = np.flatnonzero(on)
    groups = np.split(idx, np.where(np.diff(idx) > 1)[0] + 1) if len(idx) else []
    refs_arr = [np.asarray(q, float) for q in (refs or [])]

    # Identify points belonging to unsupported go-return pockets so trimming targets ONLY tips & spurs
    from .v40e_quality import _backtracks, _reference_turnaround_zones
    turn_pts = _reference_turnaround_zones(refs_arr, ppm=ppm)
    turn_tree = cKDTree(turn_pts) if len(turn_pts) else None

    def _d_at(xy_arr):
        uv = np.clip(np.round(xy_arr * ppm).astype(int), [0, 0], [W - 1, H - 1])
        return dist_in[uv[:, 1], uv[:, 0]], uv

    for gi, g in enumerate(groups):
        if len(g) < 3:
            continue
        hg = hit[g].copy()
        d_g, uv_g = _d_at(hg)
        s_g = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(hg, axis=0), axis=1))]
        # Mask of stroke ends (first/last 3.8 mm) OR unsupported backtrack zones
        end_zone = (s_g <= 3.8) | (s_g >= s_g[-1] - 3.8)
        spur_zone = np.zeros(len(g), dtype=bool)
        for ev in _backtracks(hg, tol=0.75):
            spur_len = 2.0 * float(ev["return_mm"])
            if spur_len <= 2.0:
                continue
            if turn_tree is not None:
                if float(turn_tree.query(np.asarray(ev["center"], float))[0]) <= max(8.5, 0.5 * spur_len + 4.0):
                    continue
            spur_zone |= (np.linalg.norm(hg - np.asarray(ev["center"], float), axis=1) <= 0.5 * float(ev["total_mm"]) + 2.0)
        trim_mask = end_zone | spur_zone

        # 1) Endpoint inward pullback/nudge if tip is in a thin whisker (d_in < min_d_in_mm)
        q_ref = refs_arr[gi] if gi < len(refs_arr) else None
        for end_side in (0, 1):
            s_g = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(hg, axis=0), axis=1))]
            if end_side == 0:
                end_idx = np.flatnonzero(s_g <= 4.5)
                q_anchor = q_ref[0] if q_ref is not None else None
            else:
                end_idx = np.flatnonzero(s_g >= s_g[-1] - 4.5)[::-1]
                q_anchor = q_ref[-1] if q_ref is not None else None
            if len(end_idx) >= 2 and d_g[end_idx[0]] < min_d_in_mm:
                best_in = None
                for k_in in end_idx[1:]:
                    if d_g[k_in] >= min_d_in_mm:
                        if q_anchor is None or float(np.linalg.norm(hg[k_in] - q_anchor)) <= 4.65:
                            best_in = int(k_in)
                            break
                if best_in is not None:
                    if end_side == 0:
                        hg[:best_in] = hg[best_in]
                    else:
                        hg[best_in + 1:] = hg[best_in]
                    d_g, uv_g = _d_at(hg)
        # 2) Gentle inward gradient nudge ONLY inside trim_mask where d_in < min_d_in_mm
        thin = np.flatnonzero(trim_mask & (d_g < min_d_in_mm))
        for j in thin:
            pt = hg[j].copy()
            for _ in range(4):
                u = int(np.clip(round(pt[0] * ppm), 0, W - 1))
                v = int(np.clip(round(pt[1] * ppm), 0, H - 1))
                d_cur = float(dist_in[v, u])
                if d_cur >= min_d_in_mm:
                    break
                gv = np.array([float(gx[v, u]), float(gy[v, u])], float)
                gn = float(np.linalg.norm(gv))
                if gn < 1e-6:
                    break
                step_n = min(0.35, min_d_in_mm - d_cur + 0.05)
                cand = pt + (gv / gn) * step_n
                if float(np.linalg.norm(cand - hg[j])) > 1.25:
                    break
                if q_ref is not None and (j == 0 or j == len(hg) - 1):
                    qa = q_ref[0] if j == 0 else q_ref[-1]
                    if float(np.linalg.norm(cand - qa)) > 4.70:
                        break
                uc = int(np.clip(round(cand[0] * ppm), 0, W - 1))
                vc = int(np.clip(round(cand[1] * ppm), 0, H - 1))
                if ink[vc, uc] and float(dist_in[vc, uc]) > d_cur + 1e-4:
                    pt = cand
                else:
                    break
            hg[j] = pt
        if len(hg) >= 2 and float(np.linalg.norm(np.diff(hg, axis=0), axis=1).max()) <= 0.75:
            hit[g] = hg
        # 3) Strictly non-deepening radius cap r <= d_in + max_edge_mm ONLY on trim_mask (preserves body IoU!)
        d_fin, _ = _d_at(hit[g])
        w0_g = width_from_press(P0[g, 2])
        w_cap_g = np.where(trim_mask, 2.0 * (d_fin + float(max_edge_mm)), w0_g)
        z_cap_g = np.clip(press_from_width(np.minimum(w0_g, w_cap_g)), zmin, zmax)
        zz[g] = np.minimum(P0[g, 2], z_cap_g)

    # Hard non-deepening safety assertion
    if bool(np.any(zz[on] > P0[on, 2] + 1e-6)) or bool(np.any(zz[on] > zmax + 1e-6)):
        return None
    pp = P0.copy()
    pp[:, 2] = zz
    pp[on, :2] = hit[on] + A0[on, :2] * (zz[on] / np.maximum(A0[on, 2], 0.2))[:, None]
    dt0 = np.diff(np.asarray(tr["t"], float))
    len0 = np.linalg.norm(np.diff(P0, axis=0), axis=1)
    len1 = np.linalg.norm(np.diff(pp, axis=0), axis=1)
    dt = dt0 * np.maximum(1.0, len1 / np.maximum(len0, 1e-9))
    tr_out = dict(tr, P=pp, press=np.where(on, zz, np.nan), t=float(tr["t"][0]) + np.r_[0.0, np.cumsum(dt)])
    tr_out["expressive"] = dict(tr["expressive"])
    tr_out["expressive"]["press_mm_p05_p50_p95"] = np.percentile(zz[on], [5, 50, 95]).round(2).tolist()
    return tr_out


def repair_run_candidates_v41(tr, refs, mask, ppm, width_from_press, rmax, corridor_mm=None, pull_to_ref=False):
    """V41 A2 general repair candidates (no per-letter rules):
    - Tries both mean-dist and (0.5*mean + 0.5*p90) piece assignment (fixes crossing strokes like Đ).
    - Supports up to k <= 7 pieces (for k > 4, Q-parameter ordering + neighbor swaps + 2^k dirs).
    - Evaluates topology on monotonicity-first top-20 permutations (fixes M, P, Â).
    - Tests omitting redundant short pieces (< 14 mm) when already >= 96% covered (fixes Â, Đ).
    - Near-closed ring rotation with gap < 55 mm (fixes O).
    - Optional gentle in-ink corridor pull for pieces with p95_to_Q > 5.5 mm (fixes N).
    """
    import cv2
    from scipy.ndimage import gaussian_filter1d
    from .v40_direct_ref import _shortest_path_in_ink, _segment_inside_ink, _resample_poly
    from ..tach_net_muc.stroke_reference import _stroke_topology_check

    ink = np.asarray(mask) > 0
    H, W = ink.shape
    dist = cv2.distanceTransform(ink.astype("uint8"), cv2.DIST_L2, cv2.DIST_MASK_PRECISE) / ppm
    near = distance_transform_edt(~ink, return_distances=False, return_indices=True)
    _, labels = cv2.connectedComponents(ink.astype("uint8"), connectivity=8)
    refs = [np.asarray(q, float) for q in refs]
    pieces_raw = trajectory_runs(tr, width_from_press)
    if not pieces_raw:
        return []
    trees = [cKDTree(q) for q in refs]

    def uv(p):
        return np.clip(np.round(np.asarray(p) * ppm).astype(int), [0, 0], [W - 1, H - 1])

    def anchor(q):
        x, y = uv(q)
        p = np.asarray(q, float).copy()
        if not ink[y, x]:
            p = np.array([near[1, y, x], near[0, y, x]], float) / ppm
        return p if np.linalg.norm(p - q) <= 4.5 else None

    corridor = ink
    if corridor_mm is not None:
        ref_raster = np.ones((H, W), np.uint8)
        for q in refs:
            cv2.polylines(ref_raster, [np.round(q * ppm).astype(np.int32)], False, 0, 1)
        corridor = ink & (cv2.distanceTransform(ref_raster, cv2.DIST_L2, cv2.DIST_MASK_PRECISE) <= float(corridor_mm) * ppm)

    path_cache = {}

    def join(a, b):
        d_ab = float(np.linalg.norm(a - b))
        if d_ab < 1e-5:
            return np.asarray([a, b])
        ua, va = uv(a)
        ub, vb = uv(b)
        if not ink[va, ua] or not ink[vb, ub] or labels[va, ua] != labels[vb, ub]:
            return None
        if d_ab <= 5.0 and _segment_inside_ink(a, b, ink, ppm):
            return _resample_poly(np.vstack([a, b]), 0.5)
        key = tuple(np.round(np.r_[a, b], 4))
        if key not in path_cache:
            path_cache[key] = _shortest_path_in_ink(a, b, corridor, dist * ppm, ppm,
                                                    margin_mm=max(12.0, d_ab * 0.6))
        return path_cache[key]

    def _pull_piece_in_ink(piece, Q):
        xy0 = piece["xy"].copy()
        xy = xy0.copy()
        rr0 = piece["r"].copy()
        tQ = cKDTree(Q)
        d_q, idx_q = tQ.query(xy)
        if float(np.percentile(d_q, 95)) <= 5.5:
            return piece
        far = np.flatnonzero(d_q > 4.6)
        for i in far:
            tgt = Q[idx_q[i]]
            vec = tgt - xy[i]
            nrm = float(np.linalg.norm(vec))
            if nrm < 1e-6:
                continue
            need = min(nrm - 4.2, nrm)
            best_p = xy[i]
            for frac in (1.0, 0.75, 0.5, 0.3):
                cand = xy[i] + (vec / nrm) * (need * frac)
                u_c, v_c = uv(cand)
                if ink[v_c, u_c] and float(dist[v_c, u_c]) >= 0.5:
                    best_p = cand
                    break
            xy[i] = best_p
        # Smooth displacement field so step spacing stays regular & in-ink
        if len(xy) >= 5:
            delta = xy - xy0
            d_sm = np.c_[gaussian_filter1d(delta[:, 0], 3.0, mode="nearest"),
                         gaussian_filter1d(delta[:, 1], 3.0, mode="nearest")]
            xy_sm = xy0 + d_sm
            uv_sm = uv(xy_sm)
            ok_sm = ink[uv_sm[:, 1], uv_sm[:, 0]] & (dist[uv_sm[:, 1], uv_sm[:, 0]] >= 0.45)
            xy = np.where(ok_sm[:, None], xy_sm, xy)
        # Arc-length resample at 0.5 mm and interpolate radius capped by in-ink corridor
        s0 = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
        xy_res = _resample_poly(xy, 0.5)
        if len(xy_res) >= 2 and s0[-1] > 1e-6:
            s1 = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(xy_res, axis=0), axis=1))]
            rr_res = np.interp(s1 * (s0[-1] / max(s1[-1], 1e-6)), s0, rr0)
        else:
            rr_res = rr0[:len(xy_res)].copy()
        uv_b = uv(xy_res)
        rr_res = np.minimum(rr_res, np.maximum(dist[uv_b[:, 1], uv_b[:, 0]] + 0.7, 0.5))
        return dict(xy=xy_res, r=rr_res)

    def _solve_assignment(assign_mode):
        assigned = [[] for _ in refs]
        for pc in pieces_raw:
            costs = []
            for t in trees:
                dd = t.query(pc["xy"])[0]
                if assign_mode == "p90":
                    costs.append(0.5 * float(np.mean(dd)) + 0.5 * float(np.percentile(dd, 90)))
                else:
                    costs.append(float(np.mean(dd)))
            assigned[int(np.argmin(costs))].append(pc)
        if any(not grp for grp in assigned):
            return []

        solutions = []
        for qi, (Q, group_raw) in enumerate(zip(refs, assigned)):
            group = [_pull_piece_in_ink(pc, Q) for pc in group_raw] if pull_to_ref else list(group_raw)
            start0, end0 = anchor(Q[0]), anchor(Q[-1])
            if start0 is None or end0 is None:
                return []
            Qsample = Q[np.linspace(0, len(Q) - 1, min(len(Q), 200)).astype(int)]
            tQ = cKDTree(Qsample)
            Lq = float(np.linalg.norm(np.diff(Q, axis=0), axis=1).sum())
            is_loop_q = (float(np.linalg.norm(Q[-1] - Q[0])) < 10.0 and Lq > 40.0)

            # Build variant groups: full group, plus omitting tiny redundant pieces (< 14 mm) if k >= 2
            group_variants = [group]
            if len(group) >= 2:
                lens = [float(np.linalg.norm(np.diff(p["xy"], axis=0), axis=1).sum()) for p in group]
                kept = [p for p, L in zip(group, lens) if L >= 14.0]
                if kept and len(kept) < len(group):
                    group_variants.append(kept)

            good = []

            def tolerance_anchor(q, p):
                delta = p - q
                norm = float(np.linalg.norm(delta))
                if norm <= 4.6:
                    return p.copy()
                return anchor(q + delta * (4.5 / max(norm, 1e-9)))

            for grp in group_variants:
                k = len(grp)
                if k > 7:
                    continue
                if k <= 4:
                    perms = list(itertools.permutations(range(k)))
                else:
                    # Order by median parameter along Q + adjacent swaps
                    med_par = [float(np.median(tQ.query(p["xy"])[1])) for p in grp]
                    base = tuple(np.argsort(med_par).tolist())
                    perms = [base]
                    for sw in range(k - 1):
                        b2 = list(base)
                        b2[sw], b2[sw + 1] = b2[sw + 1], b2[sw]
                        perms.append(tuple(b2))
                opts = []
                for perm in perms:
                    for reverse in itertools.product((False, True), repeat=k):
                        seq = [dict(xy=grp[j]["xy"][::-1] if rev else grp[j]["xy"],
                                    r=grp[j]["r"][::-1] if rev else grp[j]["r"]) for j, rev in zip(perm, reverse)]
                        gaps = np.r_[
                            np.linalg.norm(start0 - seq[0]["xy"][0]),
                            [np.linalg.norm(seq[j]["xy"][-1] - seq[j + 1]["xy"][0]) for j in range(k - 1)],
                            np.linalg.norm(seq[-1]["xy"][-1] - end0),
                        ]
                        pcat = np.vstack([s["xy"][::max(1, len(s["xy"]) // 32)] for s in seq])
                        par = tQ.query(pcat)[1]
                        back = float(np.maximum(-np.diff(par), 0).sum()) / max(len(Qsample), 1)
                        opts.append((float(gaps.sum()) + 20.0 * back, back, float(gaps.sum()), seq))
                # Direct topology pre-scoring before calling Dijkstra bridges:
                # for k <= 3 (<= 48 combos) test all; for k >= 4 take top-16 by (back, gaps)
                if k <= 3:
                    pre_list = opts
                else:
                    pre_list = sorted(opts, key=lambda x: (x[1], x[2]))[:16]
                topo_ranked = []
                for cost, back_v, gap_v, seq in pre_list:
                    P_raw = np.vstack([s["xy"] for s in seq])
                    rho_raw, dir_raw = _stroke_topology_check(P_raw, Q, is_closed_loop=bool(is_loop_q))
                    topo_ranked.append((bool(dir_raw and rho_raw >= 0.90), round(float(rho_raw), 3), -gap_v, cost, seq))
                topo_ranked.sort(key=lambda x: (x[0], x[1], x[2]), reverse=True)
                top_n = 10 if k <= 3 else 12
                cand_opts = [(x[3], 0.0, 0.0, x[4]) for x in topo_ranked[:top_n]]
                if k <= 3:
                    # Also keep top-4 pure gap-sorted in case topology shifts after adding bridges
                    by_gap = sorted(opts, key=lambda x: x[2])[:4]
                    seen_c = {id(x[3]) for x in cand_opts}
                    for item_o in by_gap:
                        if id(item_o[3]) not in seen_c:
                            cand_opts.append(item_o)
                for cost, _, _, seq in cand_opts:
                    start = tolerance_anchor(Q[0], seq[0]["xy"][0])
                    end = tolerance_anchor(Q[-1], seq[-1]["xy"][-1])
                    if start is None or end is None or np.linalg.norm(start - Q[0]) > 4.9 or np.linalg.norm(end - Q[-1]) > 4.9:
                        continue
                    start_r = seq[0]["r"][0] if np.linalg.norm(start - seq[0]["xy"][0]) < 1e-5 else float(np.minimum(dist[tuple(uv(start)[::-1])], rmax))
                    xy = [start[None, :]]
                    rr = [np.array([start_r])]
                    valid = True
                    for item in seq + [dict(xy=end[None, :], r=np.array([float(np.minimum(dist[tuple(uv(end)[::-1])], rmax))]))]:
                        bridge = join(xy[-1][-1], item["xy"][0])
                        if bridge is None:
                            valid = False
                            break
                        if len(bridge) > 2:
                            puv = uv(bridge[1:-1])
                            br = np.clip(dist[puv[:, 1], puv[:, 0]], 0.5, rmax)
                            xy.append(bridge[1:-1])
                            rr.append(br)
                        xy.append(item["xy"])
                        rr.append(item["r"])
                    if not valid:
                        continue
                    P = np.vstack(xy)
                    R = np.concatenate(rr)
                    keep = np.r_[True, np.linalg.norm(np.diff(P, axis=0), axis=1) > 1e-5]
                    P, R = P[keep], R[keep]
                    rho, direction = _stroke_topology_check(P, Q, is_closed_loop=bool(is_loop_q))
                    good.append(((bool(direction and rho >= 0.90), round(float(rho), 4), -cost),
                                 dict(xy=P, r=R, reference_stroke=qi + 1, span=None)))

            # Near-closed loop rotation (supports gap up to 55 mm for calligraphic O/Ơ/Ô!)
            if len(group) == 1:
                P0, R0 = group[0]["xy"], group[0]["r"]
                L0 = float(np.linalg.norm(np.diff(P0, axis=0), axis=1).sum())
                area = lambda p: 0.5 * float(np.sum(p[:, 0] * np.roll(p[:, 1], -1) - np.roll(p[:, 0], -1) * p[:, 1]))
                if np.linalg.norm(P0[-1] - P0[0]) < 55.0 and abs(area(P0)) > 200 and abs(area(Q)) > 200 and 0.65 < Lq / max(L0, 1e-9) < 1.6:
                    closing = join(P0[-1], P0[0])
                    if closing is not None:
                        puv = uv(closing[1:-1]) if len(closing) > 2 else np.zeros((0, 2), int)
                        rr_c = np.clip(dist[puv[:, 1], puv[:, 0]], 0.5, rmax) if len(puv) else np.zeros(0, float)
                        ring = np.vstack([P0, closing[1:-1]]) if len(closing) > 2 else P0.copy()
                        radius = np.r_[R0, rr_c]
                        for rev in (False, True):
                            pp = ring[::-1] if rev else ring
                            rr_ = radius[::-1] if rev else radius
                            j0 = int(np.argmin(np.linalg.norm(pp - Q[0], axis=1)))
                            pp = np.vstack([pp[j0:], pp[:j0]])
                            rr_ = np.r_[rr_[j0:], rr_[:j0]]
                            twice = np.vstack([pp, pp, pp[:1]])
                            rr2 = np.r_[rr_, rr_, rr_[:1]]
                            ss = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(twice, axis=0), axis=1))]
                            cand = np.flatnonzero((ss >= 0.65 * Lq) & (ss <= 1.25 * Lq))
                            endcost = np.linalg.norm(twice[cand] - Q[-1], axis=1) + 0.04 * np.abs(ss[cand] - Lq)
                            ranked = cand[np.argsort(endcost)]
                            accepted_s = []
                            for j1 in ranked:
                                if any(abs(ss[j1] - s1) < 8.0 for s1 in accepted_s):
                                    continue
                                accepted_s.append(float(ss[j1]))
                                P = twice[:j1 + 1].copy()
                                R = rr2[:j1 + 1].copy()
                                # Ensure endpoints within 4.6 mm of Q[0]/Q[-1]
                                st_a = tolerance_anchor(Q[0], P[0])
                                en_a = tolerance_anchor(Q[-1], P[-1])
                                if st_a is not None and np.linalg.norm(st_a - P[0]) > 1e-4:
                                    br0 = join(st_a, P[0])
                                    if br0 is not None and len(br0) >= 2:
                                        puv0 = uv(br0[:-1])
                                        P = np.vstack([br0[:-1], P])
                                        R = np.r_[np.clip(dist[puv0[:, 1], puv0[:, 0]], 0.5, rmax), R]
                                if en_a is not None and np.linalg.norm(en_a - P[-1]) > 1e-4:
                                    br1 = join(P[-1], en_a)
                                    if br1 is not None and len(br1) >= 2:
                                        puv1 = uv(br1[1:])
                                        P = np.vstack([P, br1[1:]])
                                        R = np.r_[R, np.clip(dist[puv1[:, 1], puv1[:, 0]], 0.5, rmax)]
                                keep = np.r_[True, np.linalg.norm(np.diff(P, axis=0), axis=1) > 1e-5]
                                P, R = P[keep], R[keep]
                                rho, direction = _stroke_topology_check(P, Q, is_closed_loop=bool(is_loop_q))
                                cost = abs(float(ss[j1]) - Lq) + float(np.linalg.norm(P[-1] - Q[-1]))
                                good.append(((bool(direction and rho >= 0.90), round(float(rho), 4), -cost),
                                             dict(xy=P, r=R, reference_stroke=qi + 1, span=None)))
                                if len(accepted_s) >= 4:
                                    break

            good.sort(key=lambda x: x[0], reverse=True)
            if not good:
                return []
            solutions.append([v[1] for v in good[:2]])
        return [[ss[min(i, len(ss) - 1)] for ss in solutions] for i in range(2)]

    out = _solve_assignment("p90")
    if len(refs) >= 2:
        out += _solve_assignment("mean")
    # Deduplicate runs by 1 mm rounded geometric signature (keep <= 6 distinct solutions)
    uniq = []
    seen_sig = set()
    for runs_u in out:
        sig = (
            len(runs_u),
            tuple(
                (round(float(r["xy"][0, 0])), round(float(r["xy"][0, 1])),
                 round(float(r["xy"][-1, 0])), round(float(r["xy"][-1, 1])),
                 round(float(r["xy"][len(r["xy"]) // 2, 0])), round(float(r["xy"][len(r["xy"]) // 2, 1])))
                for r in runs_u if len(r["xy"]) >= 2
            ),
        )
        if sig not in seen_sig:
            seen_sig.add(sig)
            uniq.append(runs_u)
        if len(uniq) >= 6:
            break
    return uniq


def mix_multistroke_candidates_v41(trajectories, refs, width_from_press):
    """For multi-stroke letters (len(refs) >= 2), combine per-stroke runs from different candidate
    sources (e.g., retaining V38 stroke 0 while using V40_DIRECT_REF stroke 1 on I)."""
    if len(refs) < 2 or len(trajectories) < 2:
        return []
    from ..tach_net_muc.stroke_reference import _stroke_topology_check
    per_stroke_opts = [[] for _ in refs]
    trees = [cKDTree(np.asarray(q, float)) for q in refs]
    for src_name, tr in trajectories:
        pcs = trajectory_runs(tr, width_from_press)
        if len(pcs) != len(refs):
            continue
        # Match each stroke to nearest ref
        for qi, Q in enumerate(refs):
            Q = np.asarray(Q, float)
            best = None
            for pc in pcs:
                d_mean = float(np.mean(trees[qi].query(pc["xy"])[0]))
                if best is None or d_mean < best[0]:
                    best = (d_mean, pc)
            if best is not None:
                P = best[1]["xy"]
                Lq = float(np.linalg.norm(np.diff(Q, axis=0), axis=1).sum())
                is_loop = float(np.linalg.norm(Q[-1] - Q[0])) < 10.0 and Lq > 40.0
                rho, d_ok = _stroke_topology_check(P, Q, is_closed_loop=is_loop)
                se = max(float(np.linalg.norm(P[0] - Q[0])), float(np.linalg.norm(P[-1] - Q[-1])))
                per_stroke_opts[qi].append((bool(d_ok and rho >= 0.90 and se <= 5.0), rho, -se, src_name,
                                            dict(xy=P.copy(), r=best[1]["r"].copy(), reference_stroke=qi + 1, span=None)))
    if any(not opts for opts in per_stroke_opts):
        return []
    for opts in per_stroke_opts:
        opts.sort(key=lambda x: (x[0], x[1], x[2]), reverse=True)
    # Build top mixed combination (only if it actually mixes >= 2 different sources!)
    mixed = [opts[0][4] for opts in per_stroke_opts]
    srcs = {opts[0][3] for opts in per_stroke_opts}
    if len(srcs) >= 2:
        return [mixed]
    return []
