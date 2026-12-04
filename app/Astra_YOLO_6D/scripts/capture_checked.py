"""Capture one new snapshot. Only publish bursts with no reported JPEG corruption."""
import argparse
from pathlib import Path
import subprocess
import tempfile


def capture(binary, config, destination, attempts):
    if attempts<1:
        raise ValueError("attempts must be positive")
    if destination.exists():
        raise FileExistsError(destination)
    destination.parent.mkdir(parents=True,exist_ok=True)
    for i in range(attempts):
        with tempfile.TemporaryDirectory(prefix=".capture-",dir=destination.parent) as tmp:
            candidate=Path(tmp)/"sample"
            proc=subprocess.run([binary,config,candidate],capture_output=True,text=True)
            log=proc.stdout+proc.stderr
            if proc.returncode:
                raise RuntimeError(log)
            if any(s in log.lower() for s in ("corrupt jpeg","premature end","bad huffman")):
                print(f"JPEG warning during burst {i+1}, discarding this burst",flush=True)
                continue
            if "snapshot.depth_png_verified=CV_16UC1_exact" not in log:
                raise RuntimeError("Missing depth round-trip check")
            (candidate/"capture.log").write_text(log)
            if destination.exists():
                raise FileExistsError(destination)
            candidate.rename(destination)
            print(destination.resolve())
            return
    raise RuntimeError("No burst free of reported JPEG warnings. Check USB load or change the RGB mode")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("new_snapshot",type=Path)
    p.add_argument("--config",type=Path,default=Path("config/astra.yaml"))
    p.add_argument("--binary",type=Path,default=Path.home()/".cache/astra-yolo-6d-orbbec-build/vision6d_rgbd_snapshot")
    p.add_argument("--attempts",type=int,default=3)
    a=p.parse_args()
    capture(a.binary,a.config,a.new_snapshot,a.attempts)
