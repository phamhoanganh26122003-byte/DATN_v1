"""Presentation of session-focal evidence; never rescales measured trajectories."""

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
