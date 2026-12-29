"""Complete ink of the finished letter, measured top-down on the paper (independent of the image-space ink step).

Why: the image-space extractor keeps only 'clean' late frames with strict skin/darkness gates; when the hand or
the brush stays over the sheet at the end of a video, whole strokes are lost (K, U, I, N, Ư ...). Here:

1. every frame used is warped onto the sheet (metric top-down, `px_per_mm`) with the measured sheet pose of that
   moment (writing pose for the blank sheet, ink-frame pose for the end), lens distortion included;
2. blank sheet = 90th percentile of frames before the first contact; finished letter = a HIGH percentile over many frames
   after the last contact: the brush, the marker block and shadows move, the ink does not, so any pixel that was
   uncovered once shows its true value;
3. ink = clearly darker than the blank sheet AND dark in absolute terms, kept only near where the brush actually
   touched the paper (measured contact path, `prior_mm`), small specks removed, pin-holes filled;
4. centre-line = thinning + spur pruning + tracing (same tools as the image-space step), in paper mm; width =
   2 x distance to the ink edge.
"""
from __future__ import annotations

from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence

import cv2
import numpy as np


def _remap_grid(K: np.ndarray, dist: np.ndarray, T: np.ndarray, sheet_mm: Sequence[float], ppm: float):
    W, H = float(sheet_mm[0]), float(sheet_mm[1])
    nx, ny = int(round(W * ppm)), int(round(H * ppm))
    gx, gy = np.meshgrid((np.arange(nx) + 0.5) / ppm, (np.arange(ny) + 0.5) / ppm)
    P = np.c_[gx.ravel(), gy.ravel(), np.zeros(gx.size)]
    rv, _ = cv2.Rodrigues(T[:3, :3])
    uv, _ = cv2.projectPoints(P, rv, T[:3, 3], K, dist)
    uv = uv.reshape(ny, nx, 2).astype(np.float32)
    return uv[..., 0], uv[..., 1]


def _vung_but_che(doan: Any, co_anh: Sequence[int], K: np.ndarray, dist: np.ndarray, mx: np.ndarray, my: np.ndarray) -> Optional[np.ndarray]:
    """Vùng tờ giấy (đã nắn phẳng) bị lông bút, khối mã và cán bút che trong một khung hình."""
    if not doan:
        return None
    m = np.zeros(tuple(co_anh[:2]), np.uint8)
    for cap, rong_mm in zip(doan, (30.0, 50.0, 22.0)):                   # lông và cổ bút, khối mã, cán bút
        X = np.linspace(cap[0], cap[1], 12).reshape(-1, 3)
        X = X[X[:, 2] > 50.0]
        if len(X) < 2:
            continue
        u = cv2.projectPoints(X, np.zeros(3), np.zeros(3), K, dist)[0].reshape(-1, 2)
        for a, b, z in zip(u[:-1], u[1:], X[:-1, 2]):
            if np.abs(np.r_[a, b]).max() < 1e4:
                cv2.line(m, tuple(int(round(t)) for t in a), tuple(int(round(t)) for t in b), 255, max(1, int(round(rong_mm * K[0, 0] / z))))
    if not m.any():
        return None
    return cv2.remap(m, mx, my, cv2.INTER_NEAREST, borderValue=0) > 0


def extract_ink_topdown(video: Path, K: np.ndarray, dist: np.ndarray, T_write: np.ndarray, T_ink: np.ndarray,
                        sheet_mm: Sequence[float], contact_fids: Sequence[int], touch_xy_mm: np.ndarray, n_frames: int,
                        ppm: float = 4.0, prior_mm: float = 22.0, border_mm: float = 4.0,
                        late_pct: float = 88.0,
                        picked_late_fids: Optional[Sequence[int]] = None,
                        che_but: Optional[Dict[int, Any]] = None, viet_xong: Optional[int] = None) -> Optional[Dict[str, Any]]:
    from ..to_giay_va_muc.tach_muc_trong_video import _prune_spurs, _trace_ordered_skeleton_paths, zhang_suen_thinning
    import av
    if not len(contact_fids) or not len(touch_xy_mm):
        return None
    c0, c1 = int(min(contact_fids)), int(max(contact_fids))
    bg_ids = set(range(0, max(c0 - 3, 1), max(1, (c0 - 3) // 25 or 1)))
    # end of the letter: after the last labelled contact AND the last 15 % of the video (contact labels can stop
    # early when the marker is lost while the brush is still writing)
    late_start = max(min(c1 + 6, n_frames - 1), int(0.85 * n_frames))
    late_ids = set(range(late_start, n_frames, 2))
    if len(late_ids) < 8:
        late_ids |= set(range(max(late_start - 40, 0), n_frames, 2))
    mxw, myw = _remap_grid(K, dist, T_write, sheet_mm, ppm)
    mxi, myi = _remap_grid(K, dist, T_ink, sheet_mm, ppm)
    bg, late, late_che = [], [], []
    with av.open(str(video)) as c:
        for i, fr in enumerate(c.decode(video=0)):
            if i not in bg_ids and i not in late_ids:
                continue
            g = cv2.cvtColor(fr.to_ndarray(format="bgr24"), cv2.COLOR_BGR2GRAY)
            if i in bg_ids:
                bg.append(cv2.remap(g, mxw, myw, cv2.INTER_LINEAR, borderValue=0))
            if i in late_ids:
                late.append(cv2.remap(g, mxi, myi, cv2.INTER_LINEAR, borderValue=0))
                late_che.append(_vung_but_che(che_but.get(i) if che_but else None, g.shape, K, dist, mxi, myi))
    if len(late) < 3:
        return None
    final = np.percentile(np.stack(late), late_pct, axis=0).astype(np.float32)
    if any(c is not None for c in late_che):                             # chỗ bút che: chỉ lấy các khung không bị che
        che = np.stack([c if c is not None else np.zeros(final.shape, bool) for c in late_che])
        o = che.any(axis=0)
        v = np.where(che[:, o], np.nan, np.stack(late)[:, o].astype(np.float32))
        kin = np.isnan(v).all(axis=0)                                    # che ở mọi khung: lấy ở các khung sau nét cuối, trước đó một chút
        if kin.any():
            c = np.zeros(final.shape, bool)
            c[np.nonzero(o)[0][kin], np.nonzero(o)[1][kin]] = True
            them = []
            truoc = set(range(min(viet_xong + 6, late_start), late_start, 2)) if viet_xong is not None else set()
            if truoc:
                with av.open(str(video)) as f3:
                    for i3, fr3 in enumerate(f3.decode(video=0)):
                        if i3 >= late_start:
                            break
                        if i3 in truoc:
                            g3 = cv2.cvtColor(fr3.to_ndarray(format="bgr24"), cv2.COLOR_BGR2GRAY)
                            h3 = cv2.remap(g3, mxi, myi, cv2.INTER_LINEAR, borderValue=0)[c].astype(np.float32)
                            c3 = _vung_but_che(che_but.get(i3), g3.shape, K, dist, mxi, myi)
                            if c3 is not None:
                                h3[c3[c]] = np.nan
                            them.append(h3)
            giay = float(np.percentile(final, 90))
            w = np.vstack([np.full((1, int(kin.sum())), np.nan, np.float32), *them])
            trong = np.isnan(w).all(axis=0)
            w[:, trong] = giay                                           # không khung nào thấy thì coi là giấy trắng
            v[:, kin] = np.nanpercentile(w, late_pct, axis=0)
        final[o] = np.nanpercentile(v, late_pct, axis=0).astype(np.float32)
    if bg:
        blank = np.percentile(np.stack(bg), 90, axis=0).astype(np.float32)   # brightest = paper not hidden by the hand
    else:
        blank = np.full_like(final, float(np.percentile(final, 90)))
    ny, nx = final.shape
    b = int(border_mm * ppm)
    inner = np.zeros((ny, nx), bool)
    inner[b:ny - b, b:nx - b] = True
    paper = float(np.percentile(blank[inner], 60))
    # Guard against early sheet removal before 0.85*n_frames: if < 60% of the sheet is still bright white paper
    # in the fixed tail window, re-sample from the clean pre-removal flat-sheet frames (`picked_late_fids`).
    if paper > 40.0 and float((final[inner] >= 0.68 * paper).mean()) < 0.60 and picked_late_fids:
        pf = sorted(set(int(f) for f in picked_late_fids if 0 <= int(f) < n_frames))
        if pf:
            p_lo, p_hi = max(0, min(pf) - 10), min(n_frames - 1, max(pf) + 4)
            cand_ids = set(pf) | set(range(p_lo, p_hi + 1, 2))
            late2 = []
            with av.open(str(video)) as c2:
                for i2, fr2 in enumerate(c2.decode(video=0)):
                    if i2 > p_hi:
                        break
                    if i2 not in cand_ids:
                        continue
                    g2 = cv2.cvtColor(fr2.to_ndarray(format="bgr24"), cv2.COLOR_BGR2GRAY)
                    w2 = cv2.remap(g2, mxi, myi, cv2.INTER_LINEAR, borderValue=0)
                    if float((w2[inner] >= 0.68 * paper).mean()) >= 0.72:
                        late2.append(w2)
            if len(late2) >= 3:
                final = np.percentile(np.stack(late2), late_pct, axis=0).astype(np.float32)
                late_start = max(c1 + 1, min(pf))
    # local paper level (illumination gradient over the sheet)
    paper_local = cv2.GaussianBlur(np.maximum(blank, final), (0, 0), 25 * ppm / 4)
    ink = inner & ((blank - final) >= 0.22 * paper) & (final <= 0.62 * np.maximum(paper_local, 1))
    # spatial prior: near the measured brush contact path
    prior = np.zeros((ny, nx), np.uint8)
    pts = np.round(np.asarray(touch_xy_mm) * ppm).astype(int)
    ok = (pts[:, 0] >= 0) & (pts[:, 0] < nx) & (pts[:, 1] >= 0) & (pts[:, 1] < ny)
    prior[pts[ok, 1], pts[ok, 0]] = 255
    r = int(prior_mm * ppm)
    prior = cv2.dilate(prior, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))) > 0
    m = cv2.morphologyEx(ink.astype(np.uint8) * 255, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3)))
    n, lbl, stt, _ = cv2.connectedComponentsWithStats(m)
    keep = np.zeros_like(m)
    min_area = 12.0 * ppm * ppm                                   # 12 mm^2
    for k in range(1, n):
        if stt[k, cv2.CC_STAT_AREA] < min_area:
            continue
        comp = lbl == k
        # whole ink blobs are kept if the measured brush came near ANY part of them (a stroke whose marker was lost
        # for a while is still one blob with the part that was tracked); blobs the brush never approached
        # (ink pot, resting brush, old marks) are dropped
        if (comp & prior).any():
            keep[comp] = 255
    cnts, hier = cv2.findContours(keep, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
    if hier is not None:
        for i, h in enumerate(hier[0]):
            if h[3] != -1 and abs(cv2.contourArea(cnts[i])) < 15.0 * ppm * ppm:
                cv2.drawContours(keep, cnts, i, 255, -1)
    if keep.sum() == 0:
        return None
    dmap = cv2.distanceTransform(keep, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
    skel = _prune_spurs(zhang_suen_thinning(keep), dmap, max_spur_px=int(6 * ppm))
    paths, endpoints, junctions = _trace_ordered_skeleton_paths(skel, np.full(keep.shape, -1, np.int32), dmap)
    paths = [pth for pth in paths if len(pth) >= 4]
    # ink reveal time of every centre-line point: the last frame in which it was still light (+1), followed
    # through the whole writing window on the sheet (only the centre-line points are sampled, so it is cheap)
    reveal = _reveal_frames(video, K, dist, T_write, paths, ppm, paper_local,
                            range(max(0, c0 - 5), max(late_start, c1 + 1)))
    rows: List[Dict[str, Any]] = []
    total = 0.0
    for sid, path in enumerate(paths, start=1):
        yx = np.array(path, float)
        xy = (yx[:, ::-1] + 0.5) / ppm
        w = np.array([2.0 * max(dmap[y, x] - 0.5, 0.0) / ppm for (y, x) in path])
        rf = np.array([float(reveal.get((y, x), -1)) for (y, x) in path])
        xy, w, rf = smooth_centerline(xy, w, rf)
        total += float(np.sum(np.linalg.norm(np.diff(xy, axis=0), axis=1)))
        for k in range(len(xy)):
            rows.append(dict(stroke_id=sid, sample_idx=k, reveal_frame_id=(int(rf[k]) if rf[k] >= 0 else ""),
                             x_paper_mm=round(float(xy[k, 0]), 4), y_paper_mm=round(float(xy[k, 1]), 4),
                             stroke_width_mm=round(float(w[k]), 3)))
    return dict(rows=rows, mask=keep, final=np.clip(final, 0, 255).astype(np.uint8), skeleton_length_mm=round(total, 1),
                ink_area_mm2=round(float((keep > 0).sum()) / ppm ** 2, 1), pieces=len(paths),
                frames_blank=len(bg), frames_late=len(late), px_per_mm=ppm)


def _reveal_frames(video: Path, K: np.ndarray, dist: np.ndarray, T: np.ndarray, paths, ppm: float,
                   paper_local: np.ndarray, frames) -> Dict[tuple, int]:
    import av
    pts = sorted({(y, x) for pth in paths for (y, x) in pth})
    if not pts:
        return {}
    yx = np.array(pts, float)
    P = np.c_[(yx[:, 1] + 0.5) / ppm, (yx[:, 0] + 0.5) / ppm, np.zeros(len(yx))]
    rv, _ = cv2.Rodrigues(T[:3, :3])
    uv, _ = cv2.projectPoints(P, rv, T[:3, 3], K, dist)
    mx = uv[:, 0, 0].astype(np.float32).reshape(1, -1)
    my = uv[:, 0, 1].astype(np.float32).reshape(1, -1)
    thr = 0.62 * np.array([paper_local[y, x] for y, x in pts], np.float32)
    fr_list = list(frames)
    if not fr_list:
        return {}
    lo, hi = fr_list[0], fr_list[-1]
    dark = []
    ids = []
    with av.open(str(video)) as c:
        for i, fr in enumerate(c.decode(video=0)):
            if i < lo:
                continue
            if i > hi:
                break
            g = cv2.cvtColor(fr.to_ndarray(format="bgr24"), cv2.COLOR_BGR2GRAY)
            v = cv2.remap(g, mx, my, cv2.INTER_LINEAR, borderValue=255).ravel().astype(np.float32)
            dark.append(v <= thr)
            ids.append(i)
    if not dark:
        return {}
    Dm = np.array(dark)
    if len(Dm) >= 3:                                         # 3-frame majority against single-frame glints
        pad = np.pad(Dm.astype(np.uint8), ((1, 1), (0, 0)), mode="edge")
        Dm = (pad[:-2] + pad[1:-1] + pad[2:]) >= 2
    light = ~Dm
    has = light.any(axis=0)
    last_light = (len(ids) - 1) - np.argmax(light[::-1], axis=0)
    ids = np.array(ids)
    out = {}
    for n, p in enumerate(pts):
        k = int(last_light[n]) + 1 if has[n] else 0
        out[p] = int(ids[min(k, len(ids) - 1)])
    return out


def smooth_centerline(xy: np.ndarray, w: np.ndarray, rf: np.ndarray, step_mm: float = 0.5, sigma_mm: float = 1.0):
    """Pixel skeletons are 8-connected staircases: resample every step_mm along the arc and smooth with a
    Gaussian of sigma_mm (ends pinned), so the centre-line is the stroke's middle, not the pixel grid."""
    from scipy.ndimage import gaussian_filter1d
    xy = np.asarray(xy, float)
    s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    if len(xy) < 3 or s[-1] < 2 * step_mm:
        return xy, np.asarray(w, float), np.asarray(rf, float)
    ss = np.linspace(0, s[-1], max(int(s[-1] / step_mm) + 1, 3))
    X = np.column_stack([np.interp(ss, s, xy[:, j]) for j in range(2)])
    W = np.interp(ss, s, w)
    R = np.round(np.interp(ss, s, np.where(rf >= 0, rf, np.nan))) if (rf >= 0).any() else np.full(len(ss), -1.0)
    R = np.where(np.isfinite(R), R, -1.0)
    sg = sigma_mm / step_mm
    Xs = np.column_stack([gaussian_filter1d(X[:, j], sg, mode="nearest") for j in range(2)])
    # pin the ends (no shortening of the stroke)
    n = len(Xs)
    k = min(n // 2, int(3 * sg))
    if k > 0:
        a = np.linspace(1.0, 0.0, k + 1)[:-1]
        Xs[:k] = a[:, None] * X[:k] + (1 - a[:, None]) * Xs[:k]
        Xs[n - k:] = a[::-1][:, None] * X[n - k:] + (1 - a[::-1][:, None]) * Xs[n - k:]
    return Xs, gaussian_filter1d(W, sg, mode="nearest"), R
