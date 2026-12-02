"""Plot saved partial motion only; never infer normal completion."""
from pathlib import Path
import csv,json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
D=Path(__file__).resolve().parent/'xy_phase3_extended/case/trial'
rows=[]
with (D/'timeseries.csv').open() as f:
    for r in csv.DictReader(f):
        if r['phase'] not in ('leader_translation','HOLD'):continue
        keys=['sim_time']+[f'{prefix}_{i}' for prefix in ('leader_tcp_world_evaluation','follower_tcp_world_evaluation','payload_model_gt_position') for i in range(3)]
        try:v=[float(r[k]) for k in keys]
        except (ValueError,KeyError):continue
        if np.all(np.isfinite(v)):rows.append(v)
a=np.array(rows); t=a[:,0]-a[0,0]; delta=(a[:,1:]-a[0,1:])*1000
err=np.linalg.norm(delta[:,3:6]-delta[:,:3],axis=1)
fig,axes=plt.subplots(3,1,figsize=(12,10),sharex=True)
for i,ax in enumerate(axes[:2]):
    for j,label in enumerate(('Leader TCP','Follower TCP','Object center')):ax.plot(t,delta[:,j*3+i],label=label)
    ax.set_ylabel('World '+('X','Y')[i]+' displacement [mm]');ax.grid();ax.legend()
axes[2].plot(t,err);axes[2].set_ylabel('3D displacement difference [mm]');axes[2].set_xlabel('Observer simulation time since first motion row [s]');axes[2].grid()
fig.suptitle('Interrupted XY trial: HOLD settling timeout; normal completion NOT verified')
fig.tight_layout();fig.savefig(D/'interrupted_xy.png',dpi=140);plt.close(fig)
facts={'scope':'target distance reached; HOLD settling timeout; not normal completion','reference':'first valid leader_translation observer row; same-world measured TCP/object positions','rows':len(rows),'motion_start_sim_s':float(a[0,0]),'motion_end_sim_s':float(a[-1,0]),'partial_peak_3D_displacement_difference_mm':float(err.max()),'final_displacements_mm':dict(zip(('leader','follower','object'),delta[-1].reshape(3,3).tolist()))}
(D/'interrupted_xy.json').write_text(json.dumps(facts,indent=2))
(D/'interrupted_index.html').write_text('<!doctype html><meta charset="utf-8"><title>Interrupted XY motion</title><h1>長距離XY：到達後HOLD整定待ちタイムアウト</h1><p>通常完走は未確認です。CSVの最初の有効なleader_translation行を基準としたworld変位と、その3次元差を表示します。既存の完走報告書は完走時のxy_motion_evidence.jsonがないため生成できません。今回はGUI終了は再現せず、距離到達後の整定待ちでタイムアウトしました。中距離の瞬間反力全サンプル判定とは別に、この拡張モードは既存の8 N未満0.3秒継続確認と即時26 N監視を使用します。</p><img style="max-width:100%" src="interrupted_xy.png"><p><a href="interrupted_xy.json">部分計測値</a> / <a href="result.json">元の停止結果</a> / <a href="timeseries.csv">元CSV</a></p>')
print(json.dumps(facts))
