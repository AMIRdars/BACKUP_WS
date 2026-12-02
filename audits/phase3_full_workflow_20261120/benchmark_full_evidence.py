import csv
import hashlib
import json
import os
from pathlib import Path
import sys
import time

ROOT=Path(__file__).resolve().parents[2]
OUT=Path(__file__).resolve().parent
CASE=OUT/'optimized_gui/case/trial'
sys.path.insert(0,str(ROOT/'tools'))
from compact_history import CompactHistory
import phase3_xy_evidence


def main():
    available=os.sched_getaffinity(0)
    if available.intersection({22,23}):os.sched_setaffinity(0,available.intersection({22,23}))
    frozen=json.loads((CASE/'xy_motion_evidence.json').read_text())
    rows=CompactHistory()
    with (CASE/'timeseries.csv').open() as file:
        for row in csv.DictReader(file):
            if float(row['sim_time'])<=frozen['end_sim_s']:rows.append(row)
    print('loaded',len(rows),'rows',flush=True)
    results={};expected=None
    original=phase3_xy_evidence.shared_evidence
    try:
        for variant in ['before','after']:
            namespace={}
            source=(OUT/'before/phase2_xy_evidence.py') if variant=='before' else ROOT/'tools/phase2_xy_evidence.py'
            exec(compile(source.read_text(),str(source),'exec'),namespace)
            phase3_xy_evidence.shared_evidence=namespace['motion_evidence']
            cpu=time.process_time();wall=time.monotonic()
            proof=phase3_xy_evidence.motion_evidence(rows,[1.,.5],[.8,.5],.01,extended_travel=True,
                grasp_evidence=frozen['confirmed_grip_evidence'])
            serialized=json.dumps(proof,sort_keys=True)
            results[variant]={'cpu_s':time.process_time()-cpu,'wall_s':time.monotonic()-wall,
                'passed':proof['passed'],'checks_passed':sum(proof['checks'].values()),'checks_total':len(proof['checks']),
                'evidence_sha256':hashlib.sha256(serialized.encode()).hexdigest()}
            assert proof['passed'] and len(proof['checks'])==86
            assert proof==frozen,'replay differs from the original live-run evidence'
            if expected is None:expected=serialized
            else:assert serialized==expected,'optimized evaluation changed numerical evidence'
            print(variant,results[variant],flush=True)
    finally:phase3_xy_evidence.shared_evidence=original
    results['cpu_reduction']=1-results['after']['cpu_s']/results['before']['cpu_s']
    results['live_and_both_replays_identical']=True
    (OUT/'full_evidence_benchmark.json').write_text(json.dumps(results,indent=2))


if __name__=='__main__':main()
