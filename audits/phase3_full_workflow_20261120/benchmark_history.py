import csv
import gc
import hashlib
import io
import json
import os
from pathlib import Path
import sys
import time
import tracemalloc

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools'))
from compact_history import CompactHistory
from phase3_xy_evidence import motion_evidence
from extended_grip_evidence import evaluate

OUT = Path(__file__).resolve().parent
CASE = ROOT / 'audits/phase3_lightweight_20261120/xy10_trial/trial'


def typed(row):
    output = {}
    for key, value in row.items():
        if value == '': continue
        if value in ('True', 'False'):
            output[key] = value == 'True'
        elif value == 'None':
            output[key] = None
        else:
            try: output[key] = float(value)
            except ValueError: output[key] = value
    return output


def load(factory):
    rows = factory()
    with (CASE / 'timeseries.csv').open() as file:
        for row in csv.DictReader(file): rows.append(typed(row))
    events = factory()
    for line in (CASE / 'events.jsonl').open(): events.append(json.loads(line))
    return rows, events


def main():
    available = os.sched_getaffinity(0)
    if available.intersection({18, 19}): os.sched_setaffinity(0, available.intersection({18, 19}))
    result = {}
    expected = None
    for name, factory in [('dict', list), ('compact', CompactHistory)]:
        gc.collect()
        tracemalloc.start()
        start = time.process_time()
        rows, events = load(factory)
        cpu = time.process_time() - start
        current, peak = tracemalloc.get_traced_memory()
        tracemalloc.stop()
        result[name] = dict(load_traced_cpu_s=cpu, retained_bytes=current, peak_bytes=peak,
                            rows=len(rows), events=len(events))
        start = time.process_time()
        end = json.loads((CASE / 'xy_motion_evidence.json').read_text())['end_sim_s']
        nominal = [r for r in rows if r['sim_time'] <= end]
        selected = [r for r in nominal if r['phase'] == 'leader_translation']
        proof = motion_evidence(nominal, [.06, .01], [.03, .01], extended_travel=True,
            grasp_evidence=evaluate(events, selected[0]['sim_time'], end,
                hashlib.sha256((ROOT / 'src/humbleble_ws/amir_compliance_control/amir_compliance_control/native_grasp.py').read_bytes()).hexdigest()))
        result[name]['analysis_cpu_s'] = time.process_time() - start
        serialized = json.dumps(proof, sort_keys=True)
        result[name]['evidence_sha256'] = hashlib.sha256(serialized.encode()).hexdigest()
        result[name]['checks_passed'] = sum(proof['checks'].values())
        result[name]['checks_total'] = len(proof['checks'])
        if expected is None: expected = serialized
        else: assert expected == serialized, 'compact history changed physical evidence'
        # Hash the whole CSV via a sink; do not retain another large string.
        class Sink:
            def __init__(self): self.sha = hashlib.sha256()
            def write(self, text): self.sha.update(text.encode())
        sink = Sink()
        start = time.process_time()
        if name == 'compact':
            rows.write_csv(sink)
        else:
            keys = sorted(set().union(*(r.keys() for r in rows)))
            writer = csv.DictWriter(sink, keys)
            writer.writeheader(); writer.writerows(rows)
        result[name]['export_cpu_s'] = time.process_time() - start
        result[name]['csv_sha256'] = sink.sha.hexdigest()
        del rows, events, selected, nominal, proof
    assert result['dict']['csv_sha256'] == result['compact']['csv_sha256']
    result['retained_memory_reduction'] = 1 - result['compact']['retained_bytes'] / result['dict']['retained_bytes']
    (OUT / 'history_benchmark.json').write_text(json.dumps(result, indent=2))
    print(json.dumps(result, indent=2))


if __name__ == '__main__': main()
