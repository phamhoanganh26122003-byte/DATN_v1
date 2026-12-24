"""Native resolution, bounded-memory PyAV decoder with original presentation timestamps.

Frame IDs are zero-based presentation/decode ordinals for an uninterrupted stream.
On corruption an explicit error row is yielded, then iteration fails closed: source
frame identity cannot safely be inferred after a damaged multi-frame packet.
"""
from dataclasses import dataclass
from pathlib import Path
from fractions import Fraction
import hashlib
import av

def sha256_file(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(8 * 1024 * 1024), b''): h.update(chunk)
    return h.hexdigest()

@dataclass
class FrameRecord:
    frame_id: int | None
    timestamp_s: float | None
    pts: int | None
    time_base: str
    timestamp_source: str
    decode_status: str
    image: object = None
    error: str = ''
    def row(self):
        return {k:v for k,v in vars(self).items() if k != 'image'}

class DecodeFailure(RuntimeError): pass

class VideoLoader:
    def __init__(self, path):
        self.path = Path(path).resolve()
        if not self.path.is_file(): raise FileNotFoundError(self.path)
        with av.open(str(self.path)) as c:
            if not c.streams.video: raise ValueError('No video stream')
            s = c.streams.video[0]
            self.metadata = dict(path=str(self.path), width=s.width, height=s.height,
                fps=float(s.average_rate) if s.average_rate else None,
                fps_rational=str(s.average_rate), frame_count=s.frames or None,
                duration_s=float(s.duration*s.time_base) if s.duration is not None else None,
                codec=s.codec_context.name, time_base=str(s.time_base),
                start_time_pts=s.start_time, container_metadata=dict(c.metadata),
                stream_metadata=dict(s.metadata))
    def frames(self):
        fid = 0
        with av.open(str(self.path)) as c:
            s = c.streams.video[0]
            try:
                s.thread_type = "AUTO"
            except Exception:
                pass
            try:
                for packet in c.demux(s):
                    for f in packet.decode():
                        tb = f.time_base or s.time_base
                        pts = f.pts
                        if pts is not None:
                            ts = float(pts * tb); source = 'PTS'
                        else:
                            fps = self.metadata['fps']
                            ts = fid/fps if fps else None
                            source = 'ESTIMATED_CFR' if fps else 'UNAVAILABLE'
                        if f.is_corrupt: raise DecodeFailure(f'Corrupt decoded frame at PTS {pts}')
                        yield FrameRecord(fid, ts, pts, str(tb), source, 'OK', f.to_ndarray(format='bgr24'))
                        fid += 1
            except (av.error.FFmpegError, DecodeFailure) as e:
                yield FrameRecord(None, None, None, str(s.time_base), 'UNAVAILABLE', 'DECODE_ERROR', error=str(e))
                raise DecodeFailure(f'Decode stopped after {fid} frames; no frame silently skipped') from e
        expected = self.metadata['frame_count']
        if expected is not None and fid != expected:
            yield FrameRecord(None, None, None, '', 'UNAVAILABLE', 'FRAME_COUNT_MISMATCH', error=f'{fid} decoded vs {expected} container frames')
            raise DecodeFailure('Container count mismatch; timeline incomplete')
