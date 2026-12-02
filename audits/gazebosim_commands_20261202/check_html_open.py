"""Open documented saved HTML files and the current verification report."""
from pathlib import Path
import json,os,re,subprocess
D=Path(__file__).resolve().parent;R=D.parents[1]
s=(R/'gazebosim.md').read_text();section=s.split('### 9.3 ')[1].split('## 10.')[0]
files=[R/p for p in re.findall(r'xdg-open "\$PWD/(.*?)"',section)]
files += [D/'x_arm_pull_push/posture/index.html',D/'xy_phase3_extended/case/trial/interrupted_index.html',D/'index.html']
checks=[]
for path in files:
    item={'path':str(path.relative_to(R)),'exists':path.is_file()}
    if path.is_file():
        try:
            p=subprocess.run(['xdg-open',str(path)],capture_output=True,text=True,timeout=25,env=os.environ)
            item.update(returncode=p.returncode,stdout=p.stdout[-2000:],stderr=p.stderr[-2000:])
        except subprocess.TimeoutExpired:item['error']='timeout'
    checks.append(item)
(D/'html_open_checks.json').write_text(json.dumps(checks,ensure_ascii=False,indent=2))
print(json.dumps({'files':len(checks),'opened':sum(x.get('returncode')==0 for x in checks)}))
