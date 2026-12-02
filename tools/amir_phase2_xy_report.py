#!/usr/bin/env python3
"""Phase 2 actual motion, velocity split and unloaded comparison plots."""
import argparse,csv,hashlib,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from amir_xy_report import generate as measured_report
from amir_compliance_control.xy_base_split import validate_xy_calibration


def generate(case):
    case=Path(case).resolve()
    result=json.loads((case/('held_result.json' if (case/'held_result.json').exists() else 'result.json')).read_text())
    if not result.get('xy_phase2'):raise ValueError('Phase 2 trial required')
    evidence=measured_report(case)
    unloaded=json.loads((case/'phase2_unloaded.json').read_text())
    calibration=json.loads((case/'leader_xy_odometry_calibration.json').read_text())
    validate_xy_calibration(calibration,case/'generated')
    checks=evidence['checks']
    graph=json.loads((case/'graph.json').read_text())
    live=graph.get('phase2_live_parameters')
    if live is not None:
        for robot in ('leader','follower'):
            for node in ('safety_gate','actuator_interlock'):
                checks[robot+'_'+node+'_live_zero_permission_correct']=live[f'/{robot}/{node}']['base_zero_only'] is (robot=='follower')
            checks[robot+'_audited_live_request_writer_correct']=live[f'/{robot}/controller_audit']['request_writer_name']==('leader_trajectory_node' if robot=='leader' else 'follower_arm_only')
        checks['leader_uses_no_live_world_or_experiment_GT']=not any(t.startswith(('/world/','/experiment/')) for t,_ in graph['/leader/leader_trajectory_node/subscriptions'])
    checks['unloaded_XY_both_signs_and_EE_comparison_passed']=unloaded.get('passed') is True
    checks['no_loaded_uncompensated_comparison']=unloaded.get('uncompensated_comparison_never_runs_with_payload') is True
    for axis in (0,1):
        entries=[c for c in unloaded['EE_comparisons'] if c['axis']==axis]
        values={c['variant']:c['final_EE_error_m'] for c in entries}
        checks['unloaded_compensation_reduces_endpoint_error_axis_'+str(axis)]=values['compensated']<values['uncompensated']*.2
    rows=[r for r in csv.DictReader((case/'xy_timeseries.csv').open()) if r.get('leader_comp_base_metric_velocity_body_m_s_0') not in (None,'')]
    a=lambda p,n:np.array([[float(r[p+'_'+str(i)]) for i in range(n)] for r in rows])
    t=np.array([float(r['sim_time']) for r in rows]);t-=t[0]
    fig,ax=plt.subplots(3,2,figsize=(15,12),constrained_layout=True)
    for j,axis in enumerate('XY'):
        ee=a('leader_comp_ee_reference_velocity_initial_m_s',3)[:,j]
        base=a('leader_comp_base_filtered_velocity_body_m_s',2)[:,j]
        arm=a('leader_comp_arm_residual_velocity_body_m_s',3)[:,j]
        ax[0,j].plot(t,ee*1000,label='one EE reference (initial base axes)')
        ax[0,j].plot(t,base*1000,label='own measured base, filtered (current base axes)')
        ax[0,j].plot(t,arm*1000,label='arm residual incl. measured yaw lever arm')
        ax[0,j].set_ylabel(axis+' velocity [mm/s]')
        for robot in ('leader','follower'):
            body=a(robot+'_gt_position',3)
            ax[1,j].plot(t,(body[:,j]-body[0,j])*1000,label=robot+' actual base (evaluation GT)')
        ref=a('leader_comp_base_reference_initial_m',2)
        ax[1,j].plot(t,ref[:,j]*1000,':',label='leader base planned (initial axes)')
        ax[1,j].set_ylabel(axis+' base displacement [mm]')
        values=[c for c in unloaded['EE_comparisons'] if c['axis']==j]
        ax[2,j].bar([c['variant'] for c in values],[c['final_EE_error_m']*1000 for c in values])
        ax[2,j].set_ylabel('Unloaded measured EE endpoint error [mm]')
        for row in ax[:2,j]:row.set_xlabel('Observer time from transport start [s]');row.legend(fontsize=7)
    for row in ax.flat:row.grid(alpha=.2)
    fig.suptitle('Phase 2: one world EE target; measured own-base compensation; follower base remains zero')
    for ext in ('png','pdf'):fig.savefig(case/('phase2_compensation.'+ext),dpi=130)
    plt.close(fig)
    evidence.update(passed=all(checks.values()),checks=checks,unloaded=unloaded,
        own_odometry_calibration=calibration,source_csv_sha256=hashlib.sha256((case/'timeseries.csv').read_bytes()).hexdigest())
    (case/'phase2_evidence.json').write_text(json.dumps(evidence,indent=2))
    page=(case/'xy_index.html').read_text()
    page=page.replace('</body>', '<h2>Phase 2 速度分担・未把持比較</h2><p>総合判定：'+str(evidence['passed'])+
        ' <a href="phase2_evidence.json">判定JSON</a> / <a href="phase2_unloaded.csv">未把持CSV</a> / <a href="timeseries.csv">全時系列CSV</a></p>'+ 
        '<img style="max-width:100%" src="phase2_compensation.png"></body>')
    (case/'phase2_index.html').write_text(page.replace('AMIR Phase 1 XY','AMIR Phase 2 XY'))
    return evidence


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--case',required=True,type=Path);args=p.parse_args()
    e=generate(args.case);print(json.dumps({'passed':e['passed'],'checks':len(e['checks']),
        'failed':[k for k,v in e['checks'].items() if not v]},indent=2))
    raise SystemExit(0 if e['passed'] else 1)
