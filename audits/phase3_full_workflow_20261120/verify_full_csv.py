"""Bounded-memory full-file replay of legacy/new CSV output, no source writes."""
import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools'))
from compact_history import CompactHistory


class Sink:
    def __init__(self):self.sha=hashlib.sha256();self.skip=False
    def write(self,value):
        if self.skip:self.skip=False
        else:self.sha.update(value.encode())


def verify(path):
    old=Sink();new=Sink();rows=0;blocks=0;history=CompactHistory()
    with path.open(newline='') as file:
        reader=csv.DictReader(file)
        assert reader.fieldnames==sorted(reader.fieldnames),'unexpected CSV header order'
        writer=csv.DictWriter(old,reader.fieldnames);writer.writeheader()
        for row in reader:
            writer.writerow(row);history.append(row);rows+=1
            if len(history)==500:
                new.skip=blocks>0;history.write_csv(new);history=CompactHistory();blocks+=1
        if history:
            new.skip=blocks>0;history.write_csv(new);blocks+=1
        if not blocks:history.write_csv(new)
    raw=hashlib.sha256()
    with path.open('rb') as file:
        for block in iter(lambda:file.read(1024*1024),b''):raw.update(block)
    hashes=[raw.hexdigest(),old.sha.hexdigest(),new.sha.hexdigest()]
    assert len(set(hashes))==1,'CSV re-export changed bytes'
    return {'rows':rows,'bytes':path.stat().st_size,'original_legacy_compact_sha256':hashes[0],
        'all_bytes_equal':True,'replay_buffer_rows':500}


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--case',type=Path,required=True);args=parser.parse_args()
    available=os.sched_getaffinity(0)
    if available.intersection({18,19}):os.sched_setaffinity(0,available.intersection({18,19}))
    result={name:verify(args.case/name) for name in ['timeseries.csv','control_samples.csv']}
    (args.case.parent.parent/'full_csv_integrity.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result,indent=2))


if __name__=='__main__':main()
