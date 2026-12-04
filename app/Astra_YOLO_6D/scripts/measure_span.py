"""Measure the 3D separation of two marked pixels on a single planar face."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np


def measure(snapshot, uv, rgb_calibration=None):
    d=cv2.imread(str(snapshot/"depth_raw_mm.png"),cv2.IMREAD_UNCHANGED)
    fs=cv2.FileStorage(str(snapshot/"metadata.yaml"),cv2.FILE_STORAGE_READ)
    if not fs.isOpened() or fs.getNode("registration_enabled").real()!=1 or fs.getNode("depth_unit_mm").real()!=1:
        raise ValueError("Expected registered depth in mm")
    if d is None or d.ndim!=2 or d.dtype!=np.uint16:
        raise ValueError("Expected uint16 depth")
    intr=fs.getNode("depth_output_intrinsics")
    fx,fy,cx,cy=[intr.getNode(k).real() for k in ("fx","fy","cx","cy")]
    K=np.array([[fx,0,cx],[0,fy,cy],[0,0,1.]])
    node=intr.getNode("distortion_opencv_k1_k2_p1_p2_k3")
    D=np.array([node.at(i).real() for i in range(node.size())])
    source=fs.getNode("intrinsics_source").string()
    fs.release()
    if rgb_calibration:
        data=json.loads(rgb_calibration.read_text())
        if data["resolution"]!=list(d.shape[::-1]) or data["grid"]!="raw_rgb":
            raise ValueError("Calibration grid mismatch")
        K=np.array(data["K"]);D=np.array(data["distortion"])
        source="rgb_chessboard"
    uv=np.asarray(uv,dtype=np.float64).reshape(2,2)
    rays=cv2.undistortPoints(uv[:,None,:],K,D).reshape(2,2)
    points=[]
    for (u,v),(x,y) in zip(uv.astype(int),rays):
        if not (2<=u<d.shape[1]-2 and 2<=v<d.shape[0]-2):
            raise ValueError("Select two interior pixels")
        window=d[v-2:v+3,u-2:u+3]
        good=window[window>0]
        if len(good)<13 or np.ptp(good.astype(float))>30:
            raise ValueError("Invalid or mixed-depth 5x5 neighbourhood; mark points inside the same face")
        z=float(np.median(good))
        points.append(np.array([x*z,y*z,z]))
    return {"span_mm":float(np.linalg.norm(points[1]-points[0])),
            "points_mm":[p.tolist() for p in points],"intrinsics_source":source}


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("snapshot",type=Path)
    p.add_argument("--pixels",required=True,nargs=4,type=int,metavar=("U1","V1","U2","V2"))
    p.add_argument("--known-mm",type=float,required=True)
    p.add_argument("--rgb-calibration",type=Path)
    a=p.parse_args()
    if a.known_mm<=0:
        p.error("known-mm must be positive")
    report=measure(a.snapshot,a.pixels,a.rgb_calibration)
    report["signed_error_mm"]=report["span_mm"]-a.known_mm
    report["relative_error_percent"]=100*report["signed_error_mm"]/a.known_mm
    print(json.dumps(report,indent=2))
