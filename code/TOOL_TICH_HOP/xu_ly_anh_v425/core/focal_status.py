"""Presentation of session-focal evidence; never rescales measured trajectories."""
import json
from pathlib import Path

VERIFIED = 'CORRECTED_SESSION_FOCAL_VERIFIED_BY_A4_AND_EXIF'

def annotate_session_focal(estimate):
    out=dict(estimate)
    verified=out.get('accepted') and out.get('exif_crosscheck',{}).get('status')=='PASS'
    out.update(z_status=VERIFIED if verified else 'FOCAL_NOT_VERIFIED',
               calibration_status='PROVISIONAL_CALIBRATION',
               sheet_size_confirmation='USER_CONFIRMED_A4_210x297_20261204')
    if not verified:
        out['z_warning']='FOCAL_NOT_VERIFIED: Z có thể lệch tới ~15%; giữ calibration đầu vào.'
    if verified:
        out['relative_scale_consistency_estimate_pct']=1.0
        out['uncertainty_note']='Approximate between-session consistency, not absolute accuracy or a confidence interval'
    return out

def old_focal_warning(run_dir):
    folder=Path(run_dir)
    try:
        manifest=json.loads((folder/'manifest.json').read_text('utf-8-sig'))
        cal=json.loads((folder/'configs/calibration_effective.json').read_text('utf-8-sig'))
        if abs(float(cal['camera_matrix'][0][0])-1843.6)>2:
            return ''
        paper=manifest.get('session_focal',{}).get('frames',0)>=3
        identity=manifest.get('source_sha256_before')
        index_path=Path(__file__).resolve().parents[1]/'data/session_focal_evidence_index.json'
        if not paper and identity and index_path.is_file():
            index=json.loads(index_path.read_text('utf-8'))
            paper=bool(index.get(identity,{}).get('paper_observed'))
        if not paper and identity:
            for sibling in folder.parent.glob('run_*/manifest.json'):
                other=json.loads(sibling.read_text('utf-8-sig'))
                if other.get('source_sha256_before')==identity and other.get('session_focal',{}).get('frames',0)>=3:
                    paper=True
                    break
        return 'Z cũ lệch ~+15 %, nên chạy lại (ước lượng theo phiên; PROVISIONAL).' if paper else ''
    except (OSError,ValueError,KeyError,TypeError):
        return ''
