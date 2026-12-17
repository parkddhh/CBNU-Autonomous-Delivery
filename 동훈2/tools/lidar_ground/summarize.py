"""Summarize the ground sweep without rerunning point clouds."""
import csv
import json
from pathlib import Path
import sys

import numpy as np


def load(path):
    with path.open() as file:
        return list(csv.DictReader(file))


def rate(n, d):
    return round(100 * n / d, 2) if d else None


def intsum(rows, key):
    return sum(int(row[key]) for row in rows)


def summarize(folder):
    pred = load(folder/"target_predictions.csv")
    background = load(folder/"background.csv")
    timing = load(folder/"timing.csv")
    rays = load(folder/"cone_returns.csv")
    report = {}
    for cm in (5, 10, 15, 17, 20, 25, 30):
        tag = str(cm)
        rows = [row for row in pred if row["cutoff_cm"]==tag]
        selected = [row for row in background if row["cutoff_cm"]==tag]
        t = [row for row in timing if row["cm"]==tag]
        raw_rays = [row for row in rays if row["cutoff_cm"]==tag]
        cm_report = dict(classes={}, distances={}, background={}, cone_rays={})
        for i, label in enumerate(["Cone","Pedestrian","Vehicle"]):
            actual = [r for r in rows if int(r["actual"])==i]
            per_distance = {}
            for d in (5,10,15,20,25):
                exact = [r for r in actual if float(r["meters"])==d]
                match = sum(int(r["predicted"])!=4 for r in exact)
                correct = sum(int(r["predicted"])==i for r in exact)
                combined = sum(int(r["with_recovery"])!=4 for r in exact)
                combined_correct = sum(int(r["with_recovery"])==i for r in exact)
                per_distance[d] = dict(n=len(exact), matched=match, correct=correct,
                                       accuracy_given_box=rate(correct,match),
                                       matched_with_recovery=combined, correct_with_recovery=combined_correct)
            cm_report["distances"][label] = per_distance
            n = len(actual)
            sums = {k: sum(d[k] for d in per_distance.values())
                    for k in ("matched","correct","matched_with_recovery","correct_with_recovery")}
            cm_report["classes"][label] = dict(n=n,**sums,
                                               accuracy_given_box=rate(sums["correct"],sums["matched"]))
        for group, subset in (("fixed", [r for r in selected if r["session"]=="C6mjHj"]),
                              ("tilted", [r for r in selected if float(r["tilt_deg"])>=3.])):
            n = len(subset)
            counts = {k:intsum(subset,k) for k in ("boxes","cone","ped","vehicle","other","recovery_extras",
                                                    "fixed_other_total","fixed_other_matched",
                                                    "fixed_other_as_cone","fixed_other_as_ped","fixed_other_as_vehicle")}
            false = counts["cone"]+counts["ped"]+counts["vehicle"]
            cm_report["background"][group] = dict(n=n,**counts,named_pct=rate(false,counts["boxes"]),
                                                   named_per_frame=round(false/max(1,n),3),
                                                   named_per_frame_with_recovery=round((false+counts["recovery_extras"])/max(1,n),3))
        cm_report["timing"]={k:{"median":float(np.median(v)),"p95":float(np.percentile(v,95))}
                             for k in ("model_path_ms","with_range_recovery_ms")
                             for v in [np.asarray([float(row[k]) for row in t])]}
        for d in (5,10,15,20,25):
            exact = [r for r in raw_rays if float(r["meters"])==d]
            cm_report["cone_rays"][d]=dict(raw_proxy=intsum(exact,"raw_proxy_count"),
                                          passed=intsum(exact,"passed"),
                                          frames_with_returns=sum(int(r["passed"])>0 for r in exact),
                                          frames_with_two_returns=sum(int(r["passed"])>=2 for r in exact),
                                          low_retained_for_review=intsum(exact,"low_retained_for_review"))
        cm_report["confusion"] = np.zeros((3,5),int)
        np.add.at(cm_report["confusion"],([int(r["actual"]) for r in rows],
                                         [int(r["predicted"]) for r in rows]),1)
        cm_report["confusion"] = cm_report["confusion"].tolist()
        report[cm]=cm_report
    (folder/"summary.json").write_text(json.dumps(report,indent=2))
    for cm,r in report.items():
        print(cm,[(label,v["matched"],v["correct"],v["matched_with_recovery"])
                  for label,v in r["classes"].items()],
              "bg",[(k,v["n"],v["boxes"],v["named_per_frame"],v["named_pct"],v["fixed_other_as_ped"])
                    for k,v in r["background"].items()],
              "rays",[(m,r["cone_rays"][m]["passed"]) for m in (20,25)],
              "ms",round(r["timing"]["with_range_recovery_ms"]["p95"],1))


if __name__=="__main__":
    summarize(Path(sys.argv[1]))
