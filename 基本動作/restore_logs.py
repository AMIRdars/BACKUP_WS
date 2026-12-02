"""Verify and optionally restore exact raw evidence from gzip chunks."""
from pathlib import Path
import argparse,gzip,hashlib,json,shutil,tempfile
p=argparse.ArgumentParser();p.add_argument('--verify-only',action='store_true');a=p.parse_args()
root=Path(__file__).resolve().parents[1];manifest=json.loads((root/'基本動作/compressed_logs.json').read_text())
for entry in manifest:
 target=root/entry['original']
 if not target.is_relative_to(root):raise ValueError('invalid evidence path')
 with tempfile.TemporaryFile() as joined:
  compressed=hashlib.sha256()
  for part in entry['parts']:
   ph=hashlib.sha256()
   with (root/part['path']).open('rb') as src:
    for chunk in iter(lambda:src.read(1024*1024),b''):joined.write(chunk);ph.update(chunk);compressed.update(chunk)
   if ph.hexdigest()!=part['sha256']:raise ValueError('compressed part mismatch: '+part['path'])
  if compressed.hexdigest()!=entry['compressed_sha256']:raise ValueError('gzip checksum mismatch')
  joined.seek(0);h=hashlib.sha256();size=0
  output=None;temporary=None
  if not a.verify_only and not target.exists():
   target.parent.mkdir(parents=True,exist_ok=True);temporary=Path(str(target)+'.restore_tmp');output=temporary.open('xb')
  try:
   with gzip.GzipFile(fileobj=joined,mode='rb') as src:
    for chunk in iter(lambda:src.read(1024*1024),b''):
     h.update(chunk);size+=len(chunk)
     if output:output.write(chunk)
   if output:output.close()
   if size!=entry['bytes'] or h.hexdigest()!=entry['sha256']:raise ValueError('restored checksum mismatch: '+entry['original'])
   if not a.verify_only:
    if target.exists():
     check=hashlib.sha256()
     with target.open('rb') as f:
      for b in iter(lambda:f.read(1024*1024),b''):check.update(b)
     if check.hexdigest()!=entry['sha256']:raise ValueError('refusing to replace existing different evidence: '+str(target))
    else:temporary.replace(target)
  finally:
   if output and not output.closed:output.close()
   if temporary and temporary.exists():temporary.unlink()
 print(('VERIFIED ' if a.verify_only else 'RESTORED ')+entry['original'],flush=True)
print('All raw evidence hashes match.',flush=True)
