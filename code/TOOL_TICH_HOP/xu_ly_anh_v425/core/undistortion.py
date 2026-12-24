from dataclasses import dataclass
from pathlib import Path
import hashlib,json
import cv2
import numpy as np
@dataclass
class ImageState:
    image:np.ndarray
    undistorted:bool=False
    calibration_status:str='NOT_APPLIED'
    camera_matrix:object=None
    calibration_sha256:str=''
class Undistorter:
    def __init__(self,path):
        p=Path(path);raw=p.read_bytes();d=json.loads(raw)
        self.sha256=hashlib.sha256(raw).hexdigest();self.path=str(p.resolve())
        self.K=np.asarray(d['camera_matrix'],float);self.dist=np.asarray(d['dist_coeffs'],float).ravel()
        self.size=tuple(d['image_size']);self.status=d.get('calibration_status','PROVISIONAL_CALIBRATION')
        if self.K.shape!=(3,3) or not np.isfinite(self.K).all() or self.K[0,0]<=0 or self.K[1,1]<=0 or not np.allclose(self.K[2],[0,0,1]):raise ValueError('Invalid camera matrix')
        if self.dist.size not in (4,5,8,12,14) or not np.isfinite(self.dist).all():raise ValueError('Invalid distortion coefficients')
        if len(self.size)!=2 or min(self.size)<=0:raise ValueError('Invalid calibration resolution')
        self._maps={}
    def matrix_for(self,size,allow_resize=False):
        if tuple(size)!=self.size and not allow_resize:raise ValueError(f'Calibration resolution {self.size} != image {size}; explicit resize provenance required')
        # OpenCV image-resize convention: intrinsics scale with image coordinates.
        return np.diag([size[0]/self.size[0],size[1]/self.size[1],1.])@self.K
    def apply(self,state,allow_resize=False):
        if not isinstance(state,ImageState):raise TypeError('ImageState required to track processing history')
        if state.undistorted:raise ValueError('Double undistortion prohibited')
        h,w=state.image.shape[:2];K=self.matrix_for((w,h),allow_resize)
        key=(w,h)
        if key not in self._maps:self._maps[key]=cv2.initUndistortRectifyMap(self.K if key==self.size else K,self.dist,None,K,(w,h),cv2.CV_32FC1)
        result=cv2.remap(state.image,*self._maps[key],interpolation=cv2.INTER_LINEAR)
        return ImageState(result,True,self.status,K,self.sha256)
