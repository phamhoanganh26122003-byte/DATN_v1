"""Read Canon CNTH thumbnail EXIF without modifying the source video.

Derived sensor dimensions and the 0.95–1.10 nominal-focal bounds are provisional checks,
not a measured camera calibration or a measurement of entrance-pupil location.
"""
from __future__ import annotations
import io
import math
from pathlib import Path
import struct


def read_exif_focal(video_path, image_width_px=None):
    from PIL import Image
    path = Path(video_path)
    result = dict(status='UNAVAILABLE', source=str(path.resolve()), provenance='MP4_CNTH_JPEG_EXIF',
                  focal_mm=None, lens=None, model=None, sensor_width_mm=None, fx_infinity_px=None)
    with path.open('rb') as stream:
        for payload in _scan_cnth(stream, path.stat().st_size):
            offset = payload.find(b'\xff\xd8')
            if offset < 0:
                continue
            try:
                with Image.open(io.BytesIO(payload[offset:])) as thumbnail:
                    exif = thumbnail.getexif()
                    tags = dict(exif)
                    tags.update(exif.get_ifd(34665))
                    focal = float(tags[37386])
                    resolution = float(tags[41486])
                    unit = int(tags[41488])
                    width = int(tags.get(40962) or thumbnail.width)
                    mm_per_unit = {2: 25.4, 3: 10.0, 4: 1.0, 5: 0.001}.get(unit)
                    if mm_per_unit is None or not all(math.isfinite(x) and x > 0 for x in (focal, resolution, width)):
                        continue
                    sensor = width / resolution * mm_per_unit
                    if image_width_px is None:
                        import av
                        with av.open(str(path)) as container:
                            image_width_px = container.streams.video[0].width
                    result.update(status='PROVISIONAL', model=tags.get(272), lens=tags.get(42036),
                                  focal_mm=focal, sensor_width_mm=sensor,
                                  fx_infinity_px=focal / sensor * image_width_px,
                                  video_width_px=image_width_px, exif_width_px=width,
                                  focal_plane_x_resolution=resolution, focal_plane_resolution_unit=unit)
                    return result
            except (KeyError, ValueError, TypeError, OSError, ZeroDivisionError):
                continue
    result['reason'] = 'NO_USABLE_CNTH_EXIF_FOCAL_METADATA'
    return result


def _scan_cnth(stream, length):
    """Canon may nest CNTH in proprietary atoms; validate its own size and bounds."""
    position, tail = 0, b''
    while position < length:
        stream.seek(position)
        chunk = stream.read(4 * 1024 * 1024)
        if not chunk:
            break
        block = tail + chunk
        start = 0
        while True:
            index = block.find(b'CNTH', start)
            if index < 0:
                break
            absolute = position - len(tail) + index
            if absolute >= 4:
                stream.seek(absolute - 4)
                size = struct.unpack('>I', stream.read(4))[0]
                if 8 <= size <= 32 * 1024 * 1024 and absolute - 4 + size <= length:
                    stream.seek(absolute + 4)
                    yield stream.read(size - 8)
            start = index + 4
        tail = block[-7:]
        position += len(chunk)


def crosscheck_sheet_focal(estimate, metadata):
    out = dict(estimate)
    check = dict(metadata)
    base, fx = metadata.get('fx_infinity_px'), estimate.get('fx')
    if base and fx and math.isfinite(float(fx)):
        passed = float(base) * 0.95 <= float(fx) <= float(base) * 1.10
        check.update(status='PASS' if passed else 'REVIEW', lower_px=base * 0.95,
                     upper_px=base * 1.10, sheet_fx_px=fx,
                     policy='PROVISIONAL_NOMINAL_FOCAL_FACTOR_0_95_TO_1_10')
        if not passed:
            out.update(accepted=False, review_required=True, status='REVIEW',
                       sheet_fit_reason=out.get('reason'), reason='EXIF_FOCAL_CROSSCHECK_REVIEW')
    else:
        check['status'] = 'UNAVAILABLE'
    out['exif_crosscheck'] = check
    return out
