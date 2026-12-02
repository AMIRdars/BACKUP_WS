"""Copy the current source into an isolated backup; preserve the active index."""
from pathlib import Path
from datetime import datetime
import gzip,hashlib,json,os,shutil,subprocess
R=Path(__file__).resolve().parents[2];D=Path(__file__).resolve().parent
meta=json.loads((D/'worktree.json').read_text());W=Path(meta['path']);copied={};excluded=[];archives=[]
def sha(p):
 h=hashlib.sha256()
 with p.open('rb') as f:
  for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
 return h.hexdigest()
def copy(rel):
 rel=Path(rel);s=R/rel;t=W/rel
 if s.is_symlink():
  t.parent.mkdir(parents=True,exist_ok=True)
  if t.exists() or t.is_symlink():t.unlink()
  t.symlink_to(os.readlink(s));copied[str(rel)]={'type':'symlink','target':os.readlink(s)};return
 if not s.is_file():raise FileNotFoundError(s)
 if s.stat().st_size>95*1024*1024:raise ValueError('Oversized raw input: '+str(rel))
 t.parent.mkdir(parents=True,exist_ok=True)
 if t.is_symlink():t.unlink()
 shutil.copy2(s,t);copied[str(rel)]={'type':'file','bytes':s.stat().st_size,'sha256':sha(s)}
def tree(scope,sealed=False,reports=False):
 base=R/scope
 if not base.exists():return
 for folder,dirs,files in os.walk(base):
  dirs[:]=[x for x in dirs if x not in {'.git','__pycache__','.pytest_cache','.mypy_cache'} and (sealed or x not in {'build','install','log'}) and (not reports or x not in {'source_snapshot','generated','source_tree'})]
  for name in files:
   p=Path(folder)/name;rel=p.relative_to(R)
   if name.endswith(('.pyc','.pyo','.swp','.tmp')):continue
   if reports:
    limit=1024*1024 if p.suffix in {'.csv','.jsonl','.log','.txt'} else 10*1024*1024
    if p.suffix not in {'.json','.md','.html','.png','.svg','.pdf','.py','.bash','.sh','.patch','.txt','.log','.csv','.jsonl','.tsv'} or p.stat().st_size>limit:
     excluded.append({'path':str(rel),'bytes':p.stat().st_size,'reason':'historical raw stream; selected current raw streams archived separately'});continue
   copy(rel)
# Mirror tracked edits/deletions without touching the source checkout.
for name in subprocess.check_output(['git','ls-files','-z'],cwd=R).decode().split('\0'):
 if not name:continue
 if (R/name).exists() or (R/name).is_symlink():copy(name)
 elif (W/name).is_file() or (W/name).is_symlink():(W/name).unlink()
for scope in ('src','tools','docs'):tree(scope)
for p in R.iterdir():
 if p.is_file() and (p.suffix in {'.md','.html','.pdf','.repos','.yaml','.yml','.txt','.py','.sh','.bash'} or p.name in {'.gitignore','.gitattributes','.gitmodules'}):copy(p.name)
# Historical sealed mode is retained separately, including its qualified links.
tree('.simulation_runtimes',sealed=True)
seed=Path('audits/whole_body_compliance_20261019')
for name in ('cp12_speed_release/generated_gui20','cp9_transport/generated','cp6/generated'):
 for p in (R/seed/name).iterdir():
  if p.is_file() and p.suffix in {'.json','.yaml','.urdf','.sdf'}:copy(p.relative_to(R))
for name in ('cp9_transport/metrology_02/calibration/calibration.json','cp9_transport/metrology_02/calibration/samples.jsonl','cp9_transport/metrology_02/static_proof/runtime.json','cp1/motion_run3/motion.json','cp6/calibration/calibration.json'):copy(seed/name)
for name in ('audits/COLCON_IGNORE','audits/arm_only_speed_20261109/servo_response.json','audits/arm_only_speed_continuation_20261109/approved_profile.json','audits/round_trip_command_restore_20261105/recovery.json','audits/round_trip_command_restore_20261105/installed_runtime.json'):copy(name)
cache=json.loads((R/'src/humbleble_ws/cooperative_transport_bringup/config/native_preparation_cache/manifest.json').read_text());copy(Path(cache['source_trial'])/'result.json')
# Current pass/failure reports and the representative HTML linked from gazebosim.md.
for name in ('gazebosim_commands_20261202','gazebosim_revalidation_20261203','z_fast_preparation_20261202','z_down_return_20261202','z_trial_20261130_230018_eed7e500','dual_arm_extended_push_20261116','phase3_full_workflow_20261120','validation_world_native_payload_20261202'):
 tree(Path('audits')/name,reports=True)
# Preserve exact raw CSV/events for the three reruns, losslessly compressed.
for case in ('xy_phase3_medium','upper250_gui','xy_phase3_extended'):
 base=Path('audits/gazebosim_revalidation_20261203')/case
 for rel in (base/'case/trial/timeseries.csv',base/'case/trial/events.jsonl',base/'finger_source.csv'):
  src=R/rel;dst=W/Path(str(rel)+'.gz');dst.parent.mkdir(parents=True,exist_ok=True)
  with src.open('rb') as f,dst.open('wb') as raw:
   with gzip.GzipFile(filename='',mode='wb',compresslevel=5,fileobj=raw,mtime=0) as z:shutil.copyfileobj(f,z,1024*1024)
  size=dst.stat().st_size;compressed_sha=sha(dst);parts=[]
  if size>48*1024*1024:
   with dst.open('rb') as f:
    i=1
    while chunk:=f.read(48*1024*1024):
     part=Path(str(dst)+f'.part{i:03d}');part.write_bytes(chunk);parts.append({'path':str(part.relative_to(W)),'bytes':len(chunk),'sha256':sha(part)});i+=1
   dst.unlink()
  else:parts=[{'path':str(dst.relative_to(W)),'bytes':size,'sha256':compressed_sha}]
  archives.append({'original':str(rel),'bytes':src.stat().st_size,'sha256':sha(src),'compressed_bytes':size,'compressed_sha256':compressed_sha,'parts':parts})
  print('ARCHIVED',str(rel),size,flush=True)
info=W/'基本動作';info.mkdir(exist_ok=True)
(info/'source_manifest.json').write_text(json.dumps(copied,ensure_ascii=False,indent=2))
(info/'compressed_logs.json').write_text(json.dumps(archives,ensure_ascii=False,indent=2))
(info/'excluded_large_logs.json').write_text(json.dumps(excluded,ensure_ascii=False,indent=2))
packages=subprocess.run(['dpkg-query','-W','-f=${binary:Package}\t${Version}\n','ros-humble-*','ignition-*','libignition-*','python3-numpy'],capture_output=True,text=True)
(info/'debian_packages.tsv').write_text(packages.stdout)
(info/'snapshot.json').write_text(json.dumps({**meta,'snapshot_at':datetime.now().astimezone().isoformat(),'scope':'current source, runtime inputs, calibration, docs, selected reports and exact latest-three CSV/events/finger streams','raw_uncompressed_build_install_not_included':True,'qualification':'13/16 initial checks passed; all three repeated failed; see reports, not a claim of full acceptance','models_and_guards_modified_for_backup':False,'copied_paths':len(copied),'source_bytes':sum(v.get('bytes',0) for v in copied.values()),'compressed_logs_bytes':sum(v['compressed_bytes'] for v in archives)},ensure_ascii=False,indent=2))
(D/'prepare_result.json').write_text(json.dumps({'path':str(W),'copied_paths':len(copied),'compressed_logs_bytes':sum(v['compressed_bytes'] for v in archives)},indent=2))
print(json.dumps({'copied_paths':len(copied),'compressed_logs_bytes':sum(v['compressed_bytes'] for v in archives)}),flush=True)
