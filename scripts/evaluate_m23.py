#!/usr/bin/env python3
"""Run matched full-search blocks and score coverage against a shared grid."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import datetime
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
MODES = {"solo": ("rescue","rescue"), "independent": ("team","team"), "cooperative": ("team","coop")}


def run(mode, root, seed, swap, timeout):
    map_name, controller = MODES[mode]
    command=[sys.executable,"-u",str(ROOT/"scripts/run.py"),"--map",map_name,"--mode",controller,
             "--full-search","--headless","--timeout",str(timeout),"--results",str(root/mode),"--seed",str(seed)]
    if swap:
        command.append("--swap-starts")
    log = root/(mode+".log")
    with log.open("w") as f:
        result=subprocess.run(command,cwd=ROOT,stdout=f,stderr=subprocess.STDOUT)
    run_dir=next((root/mode).glob("*/run.json"),None)
    report=run_dir.with_name("report.json") if run_dir else None
    return dict(mode=mode, returncode=result.returncode, directory=str(run_dir.parent) if run_dir else None,
                report=json.loads(report.read_text()) if report and report.is_file() else None)


def measure(block):
    reference=set().union(*(r["report"]["reachable_cells"] for r in block if r["report"]))
    for r in block:
        if r["report"]:
            covered=set(r["report"]["covered_cells"]) & reference
            r["common_coverage"]=len(covered)/max(1,len(reference))
            r["common_overlap_m2"]=0.0
            if r["mode"] != "solo":
                directory=Path(r["directory"])
                local=[set(json.loads((directory/name/"rescue.json").read_text())["local_covered"])
                       for name in ("sduog-a","sduog-b")]
                r["common_overlap_m2"]=len(local[0] & local[1] & reference)*.01
    return dict(reference_cells=len(reference), runs=block)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path)
    parser.add_argument("--jobs",type=int,choices=range(1,4),default=3)
    parser.add_argument("--timeout",type=float,default=1400)
    parser.add_argument("--repeat",action="store_true",help="Also run seed 43 with the start poses swapped")
    args=parser.parse_args()
    output=(args.output or ROOT/"results"/("m23-"+datetime.datetime.now().strftime("%Y%m%d-%H%M%S"))).resolve()
    output.mkdir(parents=True,exist_ok=False)
    blocks=[]
    for seed,swap in [(42,False)]+([(43,True)] if args.repeat else []):
        path=output/f"seed-{seed}"
        path.mkdir()
        with ThreadPoolExecutor(max_workers=args.jobs) as pool:
            futures=[pool.submit(run,m,path,seed,swap,args.timeout) for m in MODES]
            blocks.append(dict(seed=seed,swapped=swap,**measure([f.result() for f in futures])))
        (output/"comparison.json").write_text(json.dumps(blocks,indent=2)+"\n")
    for m in MODES:
        rows=[r for b in blocks for r in b["runs"] if r["mode"]==m]
        passed=sum(r["returncode"]==0 and r["report"] and r["report"]["passed"] is True for r in rows)
        print(m, f"{passed}/{len(rows)}")
    return 0 if all(r["report"] for b in blocks for r in b["runs"]) else 1


if __name__=="__main__":
    raise SystemExit(main())
