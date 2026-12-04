"""Compare a manually marked, nearly vertical RGB silhouette with a depth step across rows."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np


def measure(depth, line, radius, jump):
    x1,y1,x2,y2 = line
    if y2-y1 < 10 or not (0 <= y1 < y2 < depth.shape[0]) or radius < 2 or jump <= 0:
        raise ValueError("Mark endpoints top to bottom on one straight edge spanning >=10 rows")
    offsets = []
    for y in range(y1,y2+1):
        x = x1+(x2-x1)*(y-y1)/(y2-y1)
        left,right = round(x)-radius,round(x)+radius
        if left<0 or right>=depth.shape[1]:
            continue
        z = depth[y,left:right+1].astype(float)
        crossings = np.flatnonzero((z[:-1]>0)&(z[1:]>0)&(np.abs(np.diff(z))>=jump))
        # Multiple surfaces or a hole leave this row unmeasured.
        if len(crossings)==1:
            offsets.append(left+float(crossings[0])+.5-x)
    n = y2-y1+1
    return {"measured_rows":len(offsets),"marked_rows":n,"coverage":len(offsets)/n,
            "median_signed_dx_px":float(np.median(offsets)) if offsets else None,
            "p95_abs_dx_px":float(np.percentile(np.abs(offsets),95)) if offsets else None}


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("snapshot",type=Path)
    p.add_argument("--line",type=int,nargs=4,required=True,metavar=("X1","Y1","X2","Y2"))
    p.add_argument("--radius",type=int,default=18)
    p.add_argument("--jump-mm",type=float,default=100)
    a=p.parse_args()
    d=cv2.imread(str(a.snapshot/"depth_raw_mm.png"),cv2.IMREAD_UNCHANGED)
    if d is None or d.dtype!=np.uint16 or d.ndim!=2:
        p.error("Expected uint16 depth image")
    print(json.dumps(measure(d,a.line,a.radius,a.jump_mm),indent=2))
