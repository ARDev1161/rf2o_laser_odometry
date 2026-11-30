#!/usr/bin/env python3
import csv
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import numpy as np
spec=importlib.util.spec_from_file_location("calibration",sys.argv[2])
mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
with tempfile.TemporaryDirectory() as d:
    path=Path(d)/"pairs.csv"
    subprocess.run([sys.argv[1],str(path)],check=True,stdout=subprocess.DEVNULL)
    args=(path,"synthetic_room_only",.99,1.01,.15,.12)
    result=mod.calibrate(*args)
    print("CALIBRATION_REPLAY_PASS",json.dumps(result["report"]))
    cov=np.array(result["calibration"]["covariance"]).reshape(3,3)
    assert np.linalg.eigvalsh(cov).min()>0
    with open(path) as f:
        rows=list(csv.DictReader(f))
    rows[1]["start_ns"]=rows[0]["end_ns"]
    rows[1]["end_ns"]=str(int(rows[1]["start_ns"])+10**9)
    with open(path,"w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=rows[0].keys());w.writeheader();w.writerows(rows)
    try:mod.calibrate(*args)
    except ValueError as e:assert "overlapping" in str(e)
    else:raise AssertionError("shared scan accepted")
