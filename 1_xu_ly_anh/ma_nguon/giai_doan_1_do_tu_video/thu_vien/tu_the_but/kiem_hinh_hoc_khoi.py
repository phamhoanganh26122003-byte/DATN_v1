"""Read existing marker coordinates; distinguish fitted sticker layout from nominal CAD."""
from pathlib import Path
import json,hashlib
import numpy as np

def validate_geometry_configuration(path):
    p=Path(path);raw=p.read_bytes();d=json.loads(raw)
    if d.get('dictionary')!='DICT_4X4_50' or d.get('frame_name',d.get('coordinate_frame'))!='MARKER_BODY_FRAME':raise ValueError('Unexpected dictionary/frame')
    markers=d['markers'];ids=[m['id'] for m in markers]
    if len(ids)!=len(set(ids)) or not ids or any(type(mid) is not int or not 0<=mid<50 for mid in ids):raise ValueError('Invalid IDs')
    if d.get('total_faces')!=24 or len(markers)!=24 or set(ids)!=set(range(10,18))|set(range(30,38))|set(range(40,48)):raise ValueError('Not the expected 24-face configuration')
    if d.get('total_corners')!=96 or set(d['valid_ids'])!=set(ids):raise ValueError('Incorrect face/corner declaration')
    checks=[]
    for m in markers:
        pts=np.asarray(m['corners_3d_list_mm'],float);normal=np.asarray(m['normal'],float);normal/=np.linalg.norm(normal)
        named=np.array([m['corners_3d_mm'][k] for k in ['TL','TR','BR','BL']])
        if pts.shape!=(4,3) or not np.isfinite(pts).all() or not np.allclose(pts,named,atol=1e-5):raise ValueError('Invalid existing corners')
        nominal=11. if 10<=m['id']<=17 else 8.;edges=np.roll(pts,-1,axis=0)-pts
        size=nominal
        # Session self-calibrated snapshots (layout_selfcal.py) may carry an estimated effective sticker size;
        # the nominal CAD size must still be declared and the scale must stay within the calibration bounds.
        if d.get('layout_status')=='SESSION_SELF_CALIBRATED_PROVISIONAL' and 'marker_size_mm_nominal' in m:
            if abs(float(m['marker_size_mm_nominal'])-nominal)>1e-6 or not 0.85<=float(m['marker_size_mm'])/nominal<=1.08:raise ValueError('Session sticker scale out of bounds')
            size=float(m['marker_size_mm'])
        lengths=np.linalg.norm(edges,axis=1);plane=float(np.max(np.abs((pts-pts[0])@normal)))
        cross=np.cross(edges[0],edges[1]);cross/=np.linalg.norm(cross)
        if abs(m['marker_size_mm']-size)>1e-6 or not np.allclose(lengths,size,atol=1e-3) or plane>1e-3 or np.dot(cross,normal)>-.999:raise ValueError('Existing marker dimensions/plane/order inconsistent')
        if not np.allclose(pts.mean(0),m['center_mm'],atol=1e-3):raise ValueError('Corner center inconsistent')
        checks.append(dict(marker_id=m['id'],size_mm=size,plane_error_mm=plane,edge_lengths_mm=lengths.tolist()))
    fitted=any('physical_inplane_rot_deg' in m or 'planar_paste_offset_mm' in m for m in markers)
    return dict(source=str(p.resolve()),sha256=hashlib.sha256(raw).hexdigest(),valid=True,valid_ids=ids,corner_count=96,markers=checks,model_name=d['model_name'],coordinate_frame='MARKER_BODY_FRAME',geometry_kind='FITTED_PHYSICAL_STICKER_LAYOUT' if fitted else 'DECLARED_CAD_LAYOUT',stl_surface_check='NOT_PERFORMED_BY_2D_DETECTION_RUN',note='2D decoding does not use these 3D corners or intrinsics; fixed snapshot retained for independent pose audit')
