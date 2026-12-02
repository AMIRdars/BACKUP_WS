"""Compare complete offline reports without modifying any original run."""
import hashlib
import json
import os
from pathlib import Path
import resource
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parent
SOURCE = ROOT / 'tools/amir_phase3_xy_report.py'
CASE = ROOT / 'audits/phase3_lightweight_20261120/xy10_trial/trial'
sys.path.insert(0, str(ROOT / 'tools'))


def child(variant):
    folder = OUT / ('report_' + variant)
    folder.mkdir(exist_ok=False)
    for name in ['result.json', 'timeseries.csv', 'xy_motion_evidence.json',
                 'events.jsonl', 'source_hashes.json', 'graph.json',
                 'phase3_follower_unloaded.json', 'follower_xy_odometry_calibration.json',
                 'generated', 'jtc_state_samples.jsonl', 'source_snapshot']:
        (folder / name).symlink_to(CASE / name)
    code = (OUT / ('amir_phase3_xy_report.after.py' if variant == 'after' else 'before/amir_phase3_xy_report.py')).read_text()
    # Preserve the module's real workspace root while testing an unapplied
    # candidate. Candidate provenance is recorded separately below.
    namespace = {'__name__': 'offline_report_benchmark', '__file__': str(SOURCE)}
    exec(compile(code, str(SOURCE), 'exec'), namespace)
    cpu = time.process_time(); wall = time.monotonic()
    proof = namespace['generate'](folder)
    metrics = dict(cpu_s=time.process_time()-cpu, wall_s=time.monotonic()-wall,
        peak_rss_KiB=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
        passed=proof['passed'], checks_passed=sum(proof['checks'].values()),
        checks_total=len(proof['checks']), executable_candidate_sha256=hashlib.sha256(code.encode()).hexdigest(),
        png_sha256={p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in folder.glob('*.png')})
    (OUT / ('report_' + variant + '_metrics.json')).write_text(json.dumps(metrics, indent=2))


def main():
    if len(sys.argv) == 2:
        child(sys.argv[1]); return
    available = os.sched_getaffinity(0)
    if available.intersection({18, 19}): os.sched_setaffinity(0, available.intersection({18, 19}))
    for variant in ['before', 'after']:
        subprocess.run([sys.executable, __file__, variant], check=True)
    proofs = [json.loads((OUT / ('report_' + v) / 'phase3_evidence.json').read_text()) for v in ['before', 'after']]
    for proof in proofs:
        for key in ['case', 'analysis_source_sha256']: proof.pop(key)
    assert proofs[0] == proofs[1], 'physical evidence or acceptance changed'
    metrics = {v:json.loads((OUT / ('report_' + v + '_metrics.json')).read_text()) for v in ['before', 'after']}
    assert metrics['before']['png_sha256'] == metrics['after']['png_sha256'], 'visible graph pixels changed'
    metrics['evidence_identical_except_provenance'] = True
    metrics['all_three_PNGs_byte_identical'] = True
    metrics['cpu_reduction'] = 1 - metrics['after']['cpu_s']/metrics['before']['cpu_s']
    metrics['peak_rss_reduction'] = 1 - metrics['after']['peak_rss_KiB']/metrics['before']['peak_rss_KiB']
    (OUT / 'report_benchmark.json').write_text(json.dumps(metrics, indent=2))
    print(json.dumps(metrics, indent=2))


if __name__ == '__main__': main()
