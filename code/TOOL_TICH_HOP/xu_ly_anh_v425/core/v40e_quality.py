"""V40E geometric quality diagnostics, native raster and full pen-down endpoints.
All footprints are model predictions; no experimental image synthesis.
"""
from __future__ import annotations
import numpy as np
from scipy.spatial import cKDTree

def _backtracks(P,tol=.75):
    P=np.asarray(P,float)
    if len(P)<8:return []
    keep=np.r_[True,np.linalg.norm(np.diff(P,axis=0),axis=1)>1e-6];P=P[keep]
    s=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]
    if s[-1]<4:return []
    ss=np.linspace(0,s[-1],max(2,int(np.ceil(s[-1]/.25))+1))
    P=np.c_[np.interp(ss,s,P[:,0]),np.interp(ss,s,P[:,1])]
    tg=np.gradient(P,axis=0);tg/=np.maximum(np.linalg.norm(tg,axis=1,keepdims=True),1e-9)
    tree=cKDTree(P);mark=np.zeros(len(P),bool);prior=np.full(len(P),-1,int)
    for i,inds in enumerate(tree.query_ball_point(P,tol)):
        ii=np.array(inds,int);ii=ii[(ss[i]-ss[ii])>=3.]
        if not len(ii):continue
        ii=ii[(tg[ii]@tg[i])<-.8]
        if len(ii):
            j=int(ii[np.argmin(np.linalg.norm(P[ii]-P[i],axis=1))]);mark[i]=True;prior[i]=j
    ids=np.flatnonzero(mark)
    if not len(ids):return []
    chunks=np.split(ids,np.where(np.diff(ids)>3)[0]+1);out=[]
    for g in chunks:
        if len(g)<3:continue
        lo=int(np.min(prior[g]));hi=int(g[-1]);ret=float(ss[g[-1]]-ss[g[0]])+.25
        if ret<.75:continue
        out.append(dict(start_index=lo,end_index=hi,xy=P[lo:hi+1],return_mm=ret,total_mm=float(ss[hi]-ss[lo]),center=P[lo:hi+1].mean(0)))
    return out

def quality_metrics(tr,refs,mask,width_from_press,ppm=4.):
    import cv2
    P,A,on=np.asarray(tr['P']),np.asarray(tr['A']),np.asarray(tr['on'],bool)
    hit=P[:,:2]-A[:,:2]*(P[:,2]/np.maximum(A[:,2],.2))[:,None];width=width_from_press(P[:,2])
    ink=np.asarray(mask)>0;H,W=ink.shape
    outside=cv2.distanceTransform((~ink).astype('uint8'),cv2.DIST_L2,cv2.DIST_MASK_PRECISE)/ppm
    idx=np.flatnonzero(on);groups=np.split(idx,np.where(np.diff(idx)>1)[0]+1) if len(idx) else []
    paint=np.zeros((H,W),np.uint8);ends=np.zeros_like(paint);center_max=0.;events=[]
    ref_events=[ev for q in refs for ev in _backtracks(q)]
    ref_trees=[cKDTree(ev['xy']) for ev in ref_events]
    for gi,g in enumerate(groups):
        q=hit[g];r=width[g]*.5
        s=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(q,axis=0),axis=1))]
        ss=np.linspace(0,s[-1],max(2,int(np.ceil(s[-1]/.125))+1)) if len(q)>1 else np.array([0.])
        xy=np.c_[np.interp(ss,s,q[:,0]),np.interp(ss,s,q[:,1])];rad=np.interp(ss,s,r)
        uv=np.round(xy*ppm).astype(int);inside=(uv[:,0]>=0)&(uv[:,0]<W)&(uv[:,1]>=0)&(uv[:,1]<H)
        if (~inside).any():center_max=99.
        if inside.any():center_max=max(center_max,float(outside[uv[inside,1],uv[inside,0]].max()))
        for j,((x,y),rr) in enumerate(zip(uv,rad)):
            cv2.circle(paint,(int(x),int(y)),max(1,int(round(rr*ppm))),1,-1)
            if ss[j]<=3. or ss[j]>=ss[-1]-3.:cv2.circle(ends,(int(x),int(y)),max(1,int(round(rr*ppm))),1,-1)
        for ev in _backtracks(q):
            supported=False;distance=None
            for re,tree in zip(ref_events,ref_trees):
                dd=float(np.percentile(tree.query(ev['xy'])[0],95))
                if distance is None or dd<distance:distance=dd
                if dd<=3. and ev['total_mm']<=1.5*re['total_mm']+3.:supported=True
            events.append(dict(stroke=gi+1,total_mm=round(ev['total_mm'],3),return_mm=round(ev['return_mm'],3),center_mm=np.round(ev['center'],3).tolist(),supported_by_reference=supported,reference_p95_mm=None if distance is None else round(distance,3)))
    spill=(paint>0)&~ink;endspill=(ends>0)&~ink
    unsupported=[ev for ev in events if not ev['supported_by_reference']]
    return dict(center_out_max_mm=round(center_max,4),edge_out_max_mm=round(float(outside[paint>0].max()) if paint.any() else 0.,4),spill_mm2=round(float(spill.sum())/(ppm*ppm),4),end3mm_edge_out_max_mm=round(float(outside[ends>0].max()) if ends.any() else 0.,4),end3mm_spill_mm2=round(float(endspill.sum())/(ppm*ppm),4),backtrack_total_mm=round(sum(ev['total_mm'] for ev in events),3),backtrack_max_mm=round(max([ev['total_mm'] for ev in events]or[0.]),3),unsupported_backtrack_max_mm=round(max([ev['total_mm'] for ev in unsupported]or[0.]),3),backtracks=events,reference_backtrack_count=len(ref_events))


def _reference_turnaround_zones(refs, ink_dist_mm=None, ppm=4.0):
    """Identify points along reference strokes where the reference genuinely turns back
    (sharp cusp >= 110 deg OR opposite-direction parallel segments within local ink width)."""
    turn_pts = []
    for q in refs or []:
        Q = np.asarray(q, float)
        if len(Q) < 6:
            continue
        keep = np.r_[True, np.linalg.norm(np.diff(Q, axis=0), axis=1) > 1e-6]
        Q = Q[keep]
        if len(Q) < 6:
            continue
        s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(Q, axis=0), axis=1))]
        if s[-1] < 4.0:
            continue
        ss = np.linspace(0.0, s[-1], max(2, int(np.ceil(s[-1] / 0.5)) + 1))
        P = np.c_[np.interp(ss, s, Q[:, 0]), np.interp(ss, s, Q[:, 1])]
        # 1) Sharp U-turn / cusp along Q (chord window ~3 mm)
        k = 6
        if len(P) > 2 * k:
            v1 = P[k:-k] - P[:-2 * k]
            v2 = P[2 * k:] - P[k:-k]
            n1 = np.linalg.norm(v1, axis=1)
            n2 = np.linalg.norm(v2, axis=1)
            ok = (n1 > 0.5) & (n2 > 0.5)
            dots = np.sum(v1[ok] * v2[ok], axis=1) / (n1[ok] * n2[ok])
            cusp_idx = np.flatnonzero(ok)[dots < -0.34] + k  # >= 110 deg turn
            if len(cusp_idx):
                turn_pts.append(P[cusp_idx])
        # 2) Opposite-direction parallel passes within local stroke corridor (up to 6.5 mm)
        tg = np.gradient(P, axis=0)
        tg /= np.maximum(np.linalg.norm(tg, axis=1, keepdims=True), 1e-9)
        tr = cKDTree(P)
        opp_idx = []
        for i, inds in enumerate(tr.query_ball_point(P, 6.5)):
            ii = np.array(inds, int)
            ii = ii[np.abs(ss[i] - ss[ii]) >= 3.0]
            if len(ii) and np.any((tg[ii] @ tg[i]) < -0.55):
                opp_idx.append(i)
        if opp_idx:
            turn_pts.append(P[opp_idx])
    return np.vstack(turn_pts) if turn_pts else np.zeros((0, 2), float)


def spur_audit_metrics(tr, refs, mask, width_from_press, ppm=4.0):
    """V41 A1 brush-edge spur & go-return audit (preserves native 4 px/mm raster & exact radius r).
    Measures:
      - edge_out_max_mm, spill_mm2: brush-edge envelope (radius r) protrusion outside ink across all strokes
      - end3mm_edge_out_max_mm, end3mm_spill_mm2: brush-edge protrusion within 3 mm of BOTH stroke ends
      - unsup_go_return_max_mm: max out-and-back excursion length (2*return_mm for contiguous dead-end spurs,
        return_mm for loop self-retrace) NOT supported by a reference turnaround/cusp.
    """
    import cv2
    qm = quality_metrics(tr, refs or [], mask, width_from_press, ppm=ppm)
    turn_pts = _reference_turnaround_zones(refs or [], ppm=ppm)
    turn_tree = cKDTree(turn_pts) if len(turn_pts) else None
    unsup_max = 0.0
    annotated = []
    ink_q = np.asarray(mask) > 0
    Hq, Wq = ink_q.shape
    outside_q = cv2.distanceTransform((~ink_q).astype("uint8"), cv2.DIST_L2, cv2.DIST_MASK_PRECISE) / ppm
    Pq, Aq, onq = np.asarray(tr["P"], float), np.asarray(tr["A"], float), np.asarray(tr["on"], bool)
    hitq = Pq[:, :2] - Aq[:, :2] * (Pq[:, 2] / np.maximum(Aq[:, 2], 0.2))[:, None]
    radq = 0.5 * width_from_press(Pq[:, 2])
    idxq = np.flatnonzero(onq)
    groups_q = np.split(idxq, np.where(np.diff(idxq) > 1)[0] + 1) if len(idxq) else []
    spur_zone_edge = 0.0
    for ev in qm.get("backtracks") or []:
        ret = float(ev["return_mm"])
        tot = float(ev["total_mm"])
        # True dead-end spur length: out+back pocket vs loop overlap
        spur_len = (2.0 * ret) if (tot <= 2.5 * ret + 4.0) else ret
        sup = bool(ev.get("supported_by_reference", False))
        if not sup and turn_tree is not None:
            d_turn = float(turn_tree.query(np.asarray(ev["center_mm"], float))[0])
            if d_turn <= max(8.5, 0.5 * spur_len + 4.0):
                sup = True
        ev2 = dict(ev, spur_len_mm=round(spur_len, 3), supported_v41=sup)
        annotated.append(ev2)
        if not sup and spur_len > unsup_max:
            unsup_max = spur_len
        # brush-edge protrusion inside an unsupported go-return zone (spur edge)
        if not sup and spur_len > 2.0:
            si = int(ev["stroke"]) - 1
            if 0 <= si < len(groups_q):
                g = groups_q[si]
                c = np.asarray(ev["center_mm"], float)
                sel = g[np.linalg.norm(hitq[g] - c, axis=1) <= 0.5 * float(ev["total_mm"]) + 2.0]
                if len(sel):
                    m = np.zeros((Hq, Wq), np.uint8)
                    for j in sel:
                        cv2.circle(m, (int(round(hitq[j, 0] * ppm)), int(round(hitq[j, 1] * ppm))),
                                   max(1, int(round(radq[j] * ppm))), 1, -1)
                    sp = (m > 0) & (~ink_q)
                    if sp.any():
                        spur_zone_edge = max(spur_zone_edge, float(outside_q[sp].max()))
    gai_edge = max(float(qm["end3mm_edge_out_max_mm"]), spur_zone_edge)
    return dict(
        gai_edge_out_max_mm=round(gai_edge, 4),
        spur_zone_edge_out_max_mm=round(spur_zone_edge, 4),
        center_out_max_mm=qm["center_out_max_mm"],
        edge_out_max_mm=qm["edge_out_max_mm"],
        spill_mm2=qm["spill_mm2"],
        end3mm_edge_out_max_mm=qm["end3mm_edge_out_max_mm"],
        end3mm_spill_mm2=qm["end3mm_spill_mm2"],
        backtrack_max_mm=qm["backtrack_max_mm"],
        unsup_go_return_max_mm=round(unsup_max, 3),
        backtracks_v41=annotated,
    )
