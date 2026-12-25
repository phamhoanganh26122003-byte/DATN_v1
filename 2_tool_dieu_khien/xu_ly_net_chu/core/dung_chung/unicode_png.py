"""Unicode-safe PNG I/O for Windows; explicit decode/encode failure."""
from pathlib import Path
import cv2
import numpy as np

def read_gray(path):
    image=cv2.imdecode(np.fromfile(Path(path),dtype=np.uint8),cv2.IMREAD_GRAYSCALE)
    if image is None:raise ValueError(f'Cannot decode image: {path}')
    return image

def write_png(path,image):
    ok,encoded=cv2.imencode('.png',image)
    if not ok:raise ValueError(f'Cannot encode PNG: {path}')
    encoded.tofile(Path(path))
