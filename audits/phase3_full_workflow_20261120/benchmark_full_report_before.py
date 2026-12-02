"""Run the pre-change complete report in a separate output directory."""
import hashlib,json,os,resource,sys,time
from pathlib import Path

ROOT=Path(__file__).resolve().parents[2];OUT=Path(__file__).resolve().parent
CASE=OUT/'optimized_gui/case/trial';FOLDER=OUT/'full_report_before'
sys.path.insert(0,str(ROOT/'tools'))
available=os.sched_getaffinity(0)
if available.intersection({20,21}):os.sched_setaffinity(0,available.intersection({20,21}))
FOLDER.mkdir(exist_ok=False)
for name in ['result.json','timeseries.csv','xy_motion_evidence.json','events.jsonl','source_hashes.json',
        'graph.json','phase3_follower_unloaded.json','follower_xy_odometry_calibration.json','generated',
        'jtc_state_samples.jsonl','source_snapshot']:(FOLDER/name).symlink_to((CASE/name).resolve())
import phase3_xy_evidence
old_numeric=(OUT/'before/phase2_xy_evidence.py').read_text();namespace={}
exec(compile(old_numeric,'pre_change_phase2_xy_evidence','exec'),namespace)
phase3_xy_evidence.shared_evidence=namespace['motion_evidence']
old_report=(OUT/'before/amir_phase3_xy_report.py').read_text()
namespace={'__file__':str(ROOT/'tools/amir_phase3_xy_report.py'),'__name__':'pre_change_full_report'}
exec(compile(old_report,str(ROOT/'tools/amir_phase3_xy_report.py'),'exec'),namespace)
cpu=time.process_time();wall=time.monotonic();proof=namespace['generate'](FOLDER)
metrics={'generate_cpu_s':time.process_time()-cpu,'generate_wall_s':time.monotonic()-wall,
    'total_process_cpu_s':time.process_time(),'peak_rss_KiB':resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
    'passed':proof['passed'],'checks_passed':sum(proof['checks'].values()),'checks_total':len(proof['checks']),
    'executed_old_report_sha256':hashlib.sha256(old_report.encode()).hexdigest(),
    'executed_old_numerical_evidence_sha256':hashlib.sha256(old_numeric.encode()).hexdigest()}
current=json.loads((CASE/'phase3_evidence.json').read_text())
for p in [proof,current]:
    p.pop('case');p.pop('analysis_source_sha256')
assert proof==current,'full report evidence changed'
metrics['all_three_PNGs_byte_identical']=all(hashlib.sha256((FOLDER/name).read_bytes()).hexdigest()==hashlib.sha256((CASE/name).read_bytes()).hexdigest() for name in ['phase3_measured.png','phase3_wrench.png','phase3_joints.png'])
assert metrics['all_three_PNGs_byte_identical']
metrics['evidence_identical_except_provenance']=True
(OUT/'full_report_before_metrics.json').write_text(json.dumps(metrics,indent=2))
print(json.dumps(metrics,indent=2))
