"""Independent render of a tilted asymmetric plate with known object frame, lens and scale."""
import argparse
import json
import shutil
import subprocess
import tempfile
from unittest.mock import patch
from pathlib import Path

import cv2
import numpy as np

from check_edge import measure
from calibrate_rgb import calibrate
from make_reference import build_reference
from measure_span import measure as measure_span
from capture_checked import capture


def inside(x, y):
    return ((abs(x)<75)&(abs(y)<42)&~((x>10)&(y<5))&~((x<-52)&(y>12)))


def synthetic_camera(directory, rotation=(.29,-.23,.52), translation=(38.,-20.,850.)):
    w,h,f=320,240,420.
    K=np.array([[f,0,(w-1)/2],[0,f,(h-1)/2],[0,0,1.]])
    R=cv2.Rodrigues(np.array(rotation))[0]
    t=np.array(translation)
    # Intersect each camera ray with the object's z=0 plane.
    yy,xx=np.indices((h,w))
    rays=np.stack(((xx-K[0,2])/f,(yy-K[1,2])/f,np.ones_like(xx)),axis=-1)
    normal=R[:,2]
    z=t@normal/(rays@normal)
    obj=(rays*z[:,:,None]-t)@R
    valid=inside(obj[:,:,0],obj[:,:,1])
    depth=np.where(valid,np.rint(z),0).astype("uint16")
    cv2.imwrite(str(directory/"depth_raw_mm.png"),depth)
    cv2.imwrite(str(directory/"mask.png"),valid.astype("uint8")*255)
    # Independent model samples on a metric grid in the OBJECT frame.
    my,mx=np.mgrid[-42:43:1.5,-75:76:1.5]
    model=np.column_stack((mx[inside(mx,my)],my[inside(mx,my)],np.zeros(inside(mx,my).sum())))
    np.savetxt(directory/"part.xyz",model,fmt="%.3f")
    fs=cv2.FileStorage(str(directory/"metadata.yaml"),cv2.FILE_STORAGE_WRITE)
    for name,value in {"registration_enabled":1,"depth_unit_mm":1,"depth_output_frame":"color_optical_frame",
                       "intrinsics_source":"synthetic_known"}.items():
        fs.write(name,value)
    for key in ("depth_resolution","color_resolution"):
        fs.startWriteStruct(key,cv2.FileNode_SEQ)
        for v in (w,h): fs.write("",v)
        fs.endWriteStruct()
    fs.startWriteStruct("depth_output_intrinsics",cv2.FileNode_MAP)
    for key,v in zip(("fx","fy","cx","cy"),(f,f,K[0,2],K[1,2])):fs.write(key,v)
    fs.startWriteStruct("distortion_opencv_k1_k2_p1_p2_k3",cv2.FileNode_SEQ)
    for _ in range(5):fs.write("",0.)
    fs.endWriteStruct()
    fs.endWriteStruct()
    fs.release()
    return R,t,depth


def synthetic_board(directory):
    rows,cols,square=5,8,24
    a,b=(cols+1)*60,(rows+1)*60
    yy,xx=np.indices((b,a))
    pattern=(255*((yy//60+xx//60)%2)).astype("uint8")
    corners=np.float32([[0,0],[a-1,0],[a-1,b-1],[0,b-1]])
    world=np.float32([[0,0,0],[(cols+1)*square,0,0],[(cols+1)*square,(rows+1)*square,0],[0,(rows+1)*square,0]])
    K=np.array([[620.,0,321],[0,610.,239],[0,0,1.]])
    rng=np.random.default_rng(2026)
    files=[]
    for i in range(16):
        rv=rng.uniform([-.5,-.5,-.18],[.5,.5,.18])
        tv=rng.uniform([-145,-108,450],[-50,-25,700])
        uv=cv2.projectPoints(world,rv,tv,K,None)[0].reshape(-1,2)
        warp=cv2.getPerspectiveTransform(corners,uv)
        img=cv2.warpPerspective(pattern,warp,(640,480),borderValue=192)
        path=directory/f"view{i:02}.png"
        cv2.imwrite(str(path),img)
        files.append(path)
    fit=calibrate(files,cols,rows,square)
    rel=max(abs(np.diag(fit["K"])[:2]/np.diag(K)[:2]-1))
    assert rel<.04 and max(fit["held_out_rms_px"].values())<.8, fit
    return {"focal_max_relative_error":float(rel),"held_out_max_rms_px":max(fit["held_out_rms_px"].values())}


def verify(binary,config,save_example=None):
    with tempfile.TemporaryDirectory() as tmp:
        root=Path(tmp)
        R,t,depth=synthetic_camera(root)
        cfg=json.loads(config.read_text())
        cfg.update(mask_erode_px=0,voxel_mm=2.,templates={"part":"part.xyz"})
        cpath=root/"params.json"
        cpath.write_text(json.dumps(cfg))
        def run(label):
            out=root/label
            subprocess.run([binary,root,root/"mask.png",cpath,"part",out],check=True)
            return json.loads((out/"result.json").read_text())
        fit=run("fit")
        assert fit["status"]=="model_pose_candidate",fit
        T=np.array(fit["T_camera_object"])
        delta_mm=np.linalg.norm(T[:3,3]-t)
        delta_deg=np.degrees(np.arccos(np.clip((np.trace(R.T@T[:3,:3])-1)/2,-1,1)))
        assert delta_mm<4 and delta_deg<3 and abs(np.linalg.det(T[:3,:3])-1)<1e-6,(delta_mm,delta_deg)
        if save_example:
            save_example.mkdir(parents=True,exist_ok=False)
            for name in ("metadata.yaml","depth_raw_mm.png","mask.png","part.xyz","params.json"):
                shutil.copyfile(root/name,save_example/name)
            estimate_dir=save_example/"estimate"
            estimate_dir.mkdir()
            shutil.copyfile(root/"fit/cloud_mm.ply",estimate_dir/"cloud_mm.ply")
            (estimate_dir/"result.json").write_text(json.dumps(dict(fit,template="../part.xyz"),indent=2))
            truth=np.eye(4)
            truth[:3,:3],truth[:3,3]=R,t
            (save_example/"ground_truth.json").write_text(json.dumps({
                "dataset":"synthetic_asymmetric_plate","unit":"mm","T_camera_object":truth.tolist(),
                "translation_error_mm":float(delta_mm),"rotation_error_deg":float(delta_deg)},indent=2))
        cfg["templates"]={}
        cpath.write_text(json.dumps(cfg))
        assert run("no_model")["status"]=="visible_surface_only"
        ref_cfg=build_reference(root/"no_model",root/"reference",cpath)
        first=json.loads((root/"reference/reference_frame.json").read_text())
        second=root/"second"
        second.mkdir()
        R2,t2,_=synthetic_camera(second,(.20,-.34,.75),(51.,-38.,900.))
        subprocess.run([binary,second,second/"mask.png",ref_cfg,"part",second/"out"],check=True)
        report2=json.loads((second/"out/result.json").read_text())
        assert report2["status"]=="model_pose_candidate",report2
        pose1=np.eye(4);pose1[:3,:3],pose1[:3,3]=R,t
        pose2=np.eye(4);pose2[:3,:3],pose2[:3,3]=R2,t2
        expected=pose2@np.linalg.inv(pose1)@np.array(first["T_camera_reference_first_view"])
        actual=np.array(report2["T_camera_object"])
        ref_mm=float(np.linalg.norm(actual[:3,3]-expected[:3,3]))
        ref_deg=float(np.degrees(np.arccos(np.clip((np.trace(expected[:3,:3].T@actual[:3,:3])-1)/2,-1,1))))
        assert ref_mm<4 and ref_deg<3,(ref_mm,ref_deg)
        flat=np.full_like(depth,1000)
        cv2.imwrite(str(root/"depth_raw_mm.png"),flat)
        span=measure_span(root,[100,100,142,100])
        assert abs(span["span_mm"]-100)<1e-6,span
        # Square planar object: multiple equally good rotations must be withheld.
        sym=root/"symmetric"
        sym.mkdir()
        (sym/"metadata.yaml").write_bytes((root/"metadata.yaml").read_bytes())
        cv2.imwrite(str(sym/"depth_raw_mm.png"),flat)
        square=np.zeros_like(depth,dtype=np.uint8);square[104:136,144:176]=255
        cv2.imwrite(str(sym/"mask.png"),square)
        sy,sx=np.nonzero(square)
        np.savetxt(sym/"part.xyz",np.column_stack(((sx-159.5)*1000/420,(sy-119.5)*1000/420,np.zeros_like(sx))))
        symcfg=dict(cfg,templates={"part":"part.xyz"},voxel_mm=1.)
        (sym/"params.json").write_text(json.dumps(symcfg))
        subprocess.run([binary,sym,sym/"mask.png",sym/"params.json","part",sym/"out"],check=True)
        assert json.loads((sym/"out/result.json").read_text())["status"]=="ambiguous_orientation"
        # Verify native warning text triggers rejection even when decoder returns success.
        calls=[]
        def fake_burst(cmd,**kwargs):
            calls.append(1)
            cmd[-1].mkdir()
            return subprocess.CompletedProcess(cmd,0,"snapshot.depth_png_verified=CV_16UC1_exact",
                "Corrupt JPEG data" if len(calls)==1 else "")
        with patch("capture_checked.subprocess.run",side_effect=fake_burst):
            capture(binary,cpath,root/"checked",2)
        assert len(calls)==2 and (root/"checked/capture.log").is_file()
        cv2.imwrite(str(root/"depth_raw_mm.png"),np.zeros_like(depth))
        assert run("empty")["status"]=="insufficient_depth"
        meta=root/"metadata.yaml"
        meta.write_text(meta.read_text().replace("registration_enabled: 1","registration_enabled: 0"))
        rc=subprocess.run([binary,root,root/"mask.png",cpath,"part",root/"off"],capture_output=True)
        assert rc.returncode and b"D2C" in rc.stderr
        step=np.full((40,64),1200,np.uint16)
        step[:,:34]=800
        metric=measure(step,(30,4,30,34),12,100)
        assert metric["median_signed_dx_px"]==3.5
        return {"synthetic_translation_error_mm":delta_mm,"synthetic_rotation_error_deg":delta_deg,
                "icp_inlier_rmse_mm":fit["inlier_rmse_mm"],"edge_known_offset_px":3.5,
                "missing_template_zero_depth_registration_off":"passed",
                "symmetric_pose_withheld":True,"span_known_100mm":span["span_mm"],
                "first_reference_second_view_mm":ref_mm,"first_reference_second_view_deg":ref_deg,
                "synthetic_rgb_calibration":synthetic_board(root)}


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--geometry",type=Path,default=Path.home()/".cache/astra-yolo-6d-orbbec-build/vision6d_geometry")
    parser.add_argument("--config",type=Path,default=Path("config/geometry.json"))
    parser.add_argument("--save-example",type=Path,help="preserve positive fixture and ground truth in a new directory")
    args=parser.parse_args()
    print(json.dumps(verify(args.geometry,args.config,args.save_example),indent=2))
