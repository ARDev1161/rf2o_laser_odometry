#!/usr/bin/env python3
"""Calibrate final pair-local RF2O delta covariance from independent reference deltas."""
import argparse
import csv
import json
import math
from pathlib import Path
import numpy as np

CHI2_95_DOF3=7.814727903251179
FIELDS=("truth_x","truth_y","truth_yaw","estimate_x","estimate_y","estimate_yaw")
def angle(x):
    return math.atan2(math.sin(x),math.cos(x))

def calibrate(path, calibration_id, min_dt, max_dt, max_translation, max_yaw,
              minimum_samples=100, minimum_validation_coverage=.90):
    limits=(min_dt,max_dt,max_translation,max_yaw)
    if not calibration_id or len(calibration_id)>128 or not all(math.isfinite(x) for x in limits) or not (
        0<min_dt<=max_dt and max_translation>0 and 0<max_yaw<=math.pi):
        raise ValueError("invalid explicit calibration envelope")
    if minimum_samples<100 or not .90<=minimum_validation_coverage<=1:
        raise ValueError("minimum 100 pairs/split and validation coverage >=90%")
    errors={s:[] for s in ("fit","scale","validate")}
    sessions={}
    spans={}
    with open(path,newline="") as f:
        for row in csv.DictReader(f):
            split,session=row["split"],row["session"]
            if split not in errors or not session:
                raise ValueError("invalid split/session")
            if sessions.setdefault(session,split)!=split:
                raise ValueError("session reused across splits")
            start,end=int(row["start_ns"]),int(row["end_ns"])
            if start<=0 or end<=start:
                raise ValueError("invalid interval")
            spans.setdefault(session,[]).append((start,end))
            dt=(end-start)*1e-9
            truth=np.array([float(row[k]) for k in FIELDS[:3]])
            estimate=np.array([float(row[k]) for k in FIELDS[3:]])
            if not np.isfinite(truth).all() or not np.isfinite(estimate).all():
                raise ValueError("nonfinite delta")
            if not min_dt-1e-12<=dt<=max_dt+1e-12 or any(
                np.linalg.norm(v[:2])>max_translation or abs(v[2])>max_yaw for v in (truth,estimate)):
                raise ValueError("pair outside declared envelope; do not silently filter calibration errors")
            error=estimate-truth
            error[2]=angle(error[2])
            errors[split].append(error)
    for seq in spans.values():
        seq.sort()
        if any(a[1]>=b[0] for a,b in zip(seq,seq[1:])):
            raise ValueError("shared scan or overlapping pair interval")
    if any(len(v)<minimum_samples for v in errors.values()):
        raise ValueError("insufficient independent pairs per split")
    fit,scale,validate=(np.asarray(errors[s]) for s in ("fit","scale","validate"))
    # Second moment about zero preserves systematic error instead of hiding it.
    cov=fit.T@fit/len(fit)
    eigen=np.linalg.eigvalsh(cov)
    if not np.isfinite(eigen).all() or eigen[0]<=0 or eigen[0]<=1e-12*eigen[-1]:
        raise ValueError("rank-deficient covariance; collect richer data, no artificial floor")
    def nis(x,c):
        whiten=np.linalg.solve(np.linalg.cholesky(c),x.T)
        return np.sum(whiten*whiten,axis=0)
    ordered=np.sort(nis(scale,cov))
    k=min(len(ordered)-1,math.ceil(.95*(len(ordered)+1))-1)
    inflation=max(1.,float(ordered[k]/CHI2_95_DOF3))
    cov*=inflation
    v=nis(validate,cov)
    coverage=float(np.mean(v<=CHI2_95_DOF3))
    if coverage<minimum_validation_coverage:
        raise ValueError(f"held-out coverage {coverage:.3f} below {minimum_validation_coverage:.3f}; no profile")
    return {"calibration":{"id":calibration_id,"covariance":cov.ravel().tolist(),
                           "min_dt":min_dt,"max_dt":max_dt,
                           "max_translation":max_translation,"max_yaw":max_yaw},
            "report":{"sample_count":{k:len(x) for k,x in errors.items()},
                      "sessions":sessions,"inflation":inflation,
                      "validation_coverage_95_ellipsoid":coverage,
                      "validation_mean_nis":float(v.mean()),
                      "fit_bias":fit.mean(axis=0).tolist(),
                      "validation_bias":validate.mean(axis=0).tolist(),
                      "validation_rmse":np.sqrt((validate**2).mean(axis=0)).tolist()}}
def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("csv");p.add_argument("output")
    p.add_argument("--id",required=True);p.add_argument("--min-dt",type=float,required=True)
    p.add_argument("--max-dt",type=float,required=True);p.add_argument("--max-translation",type=float,required=True)
    p.add_argument("--max-yaw",type=float,required=True)
    a=p.parse_args()
    result=calibrate(a.csv,a.id,a.min_dt,a.max_dt,a.max_translation,a.max_yaw)
    Path(a.output).write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")
    print(json.dumps(result["report"],allow_nan=False))
if __name__=="__main__":
    main()
