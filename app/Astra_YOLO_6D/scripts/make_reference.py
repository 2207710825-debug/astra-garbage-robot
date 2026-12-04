"""Create a first-view template for ONE rigid object and a config to match it again."""
import argparse
import json
from pathlib import Path
import numpy as np


def build_reference(instance, output, config):
    result = json.loads((instance/"result.json").read_text())
    if result["status"] != "visible_surface_only":
        raise ValueError("Choose a usable untemplated instance")
    with (instance/"cloud_mm.ply").open() as stream:
        for line in stream:
            if line.strip()=="end_header":
                break
        points=np.loadtxt(stream,ndmin=2)
    if points.shape[1]!=3 or len(points)<30:
        raise ValueError("Need at least 30 visible XYZ samples")
    center=np.array(result["visible_centroid_mm"])
    axes=np.array(result["pca_axes_columns"])
    local=(points-center) @ axes
    output.mkdir(parents=True,exist_ok=False)
    np.savetxt(output/"reference.xyz",local,fmt="%.7f")
    settings=json.loads(config.read_text())
    settings["templates"]={result["class"]:"reference.xyz"}
    (output/"geometry.json").write_text(json.dumps(settings,indent=2))
    T=np.eye(4)
    T[:3,:3],T[:3,3]=axes,center
    (output/"reference_frame.json").write_text(json.dumps({
        "source_instance":str(instance.resolve()),"class":result["class"],"unit":"mm",
        "frame_definition":"first visible surface centroid and first-view PCA axes",
        "T_camera_reference_first_view":T.tolist()},indent=2))
    return output/"geometry.json"


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("instance",type=Path)
    p.add_argument("new_folder",type=Path)
    p.add_argument("--config",type=Path,default=Path("config/geometry.json"))
    a=p.parse_args()
    print(build_reference(a.instance,a.new_folder,a.config))
