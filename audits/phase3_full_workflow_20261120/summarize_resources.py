"""Summarize external whole-process measurements; CPU 100% means one core."""
import csv
import json
from pathlib import Path
import statistics

OUT = Path(__file__).resolve().parent


def role(command):
    for text, label in [('ign gazebo -g', 'Gazebo GUI'), ('ign gazebo -s', 'Gazebo physics'),
        ('tools/amir_af_trial.py --stage', 'Evaluator'), ('/follower_arm_first ', 'Follower'),
        ('/leader_xy_split ', 'Leader'), ('/safety_gate ', 'Safety gates'),
        ('/actuator_interlock ', 'Actuator interlocks'), ('/wrench_preprocessor ', 'Wrench preprocessing'),
        ('grip_maintenance', 'Grip maintenance'), ('/native_grasp_monitor ', 'Grip monitors')]:
        if text in command: return label
    return 'Other launch processes'


def summarize(folder):
    ticks = {}
    with (folder / 'resources.csv').open() as file:
        for row in csv.DictReader(file):
            wall = float(row['wall_s'])
            tick = ticks.setdefault(wall, dict(wall_s=wall, phase=row['phase'],
                sim_s=float(row['sim_s']) if row['sim_s'] else None,
                motion_sim_s=float(row['motion_sim_s']) if row['motion_sim_s'] else None,
                rtf=float(row['rtf']) if row['rtf'] else None, rss_bytes=0, evaluator_rss_bytes=0,
                cpu_percent={}, evaluator_cpu_percent=0))
            label = role(row['role'])
            tick['rss_bytes'] += int(row['rss_bytes'])
            tick['cpu_percent'][label] = tick['cpu_percent'].get(label, 0) + float(row['cpu_percent'] or 0)
            if label == 'Evaluator':
                tick['evaluator_rss_bytes'] = int(row['rss_bytes'])
                tick['evaluator_cpu_percent'] = float(row['cpu_percent'] or 0)
    ticks = list(ticks.values())
    phases = {}
    for tick in ticks: phases.setdefault(tick['phase'], []).append(tick)
    summary = {}
    for phase, values in phases.items():
        labels = set().union(*(v['cpu_percent'] for v in values))
        summary[phase] = dict(sample_count=len(values), first_wall_s=values[0]['wall_s'], last_wall_s=values[-1]['wall_s'],
            evaluator_peak_MiB=max(v['evaluator_rss_bytes'] for v in values)/2**20,
            mean_cpu_percent_by_role={label:statistics.mean(v['cpu_percent'].get(label,0) for v in values) for label in sorted(labels)})
    # Compare a matched middle section of the initial-motion baseline. Never
    # include CSV export/teardown or compare different commanded positions.
    central = [t for t in ticks if t['phase']=='leader_translation' and t['motion_sim_s'] is not None and 60<=t['motion_sim_s']<=100]
    compare = None
    if central:
        labels = set().union(*(v['cpu_percent'] for v in central))
        compare = dict(motion_sim_s=[central[0]['motion_sim_s'],central[-1]['motion_sim_s']],
            mean_RTF=statistics.mean(t['rtf'] for t in central if t['rtf'] is not None),
            evaluator_peak_MiB=max(t['evaluator_rss_bytes'] for t in central)/2**20,
            mean_cpu_percent_by_role={label:statistics.mean(t['cpu_percent'].get(label,0) for t in central) for label in sorted(labels)})
    result = dict(phase_samples=summary, matched_initial_motion_60_to_100_sim_s=compare,
        evaluator_peak_MiB=max(t['evaluator_rss_bytes'] for t in ticks)/2**20,
        scope='external /proc samples every 2 wall seconds; CPU 100%=one logical CPU; summed RSS includes shared mappings; phase from 1Hz read-only progress file')
    (folder / 'resource_summary.json').write_text(json.dumps(result, indent=2))
    with (folder / 'resource_summary.csv').open('w') as file:
        writer = csv.writer(file)
        writer.writerow(['wall_s','phase','simulation_s','motion_sim_s','RTF','evaluator_RSS_MiB','evaluator_CPU_percent','owned_sum_RSS_MiB'])
        for t in ticks: writer.writerow([t['wall_s'],t['phase'],t['sim_s'],t['motion_sim_s'],t['rtf'],t['evaluator_rss_bytes']/2**20,t['evaluator_cpu_percent'],t['rss_bytes']/2**20])
    return result, ticks


def main():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    results = {}; fig, ax = plt.subplots(3,1,figsize=(12,11),constrained_layout=True)
    for name in ['baseline_gui','optimized_gui']:
        folder = OUT / name
        if not (folder / 'resources.csv').exists(): continue
        result, ticks = summarize(folder); results[name] = result
        x = [t['wall_s']/60 for t in ticks]
        ax[0].plot(x,[t['evaluator_rss_bytes']/2**20 for t in ticks],label=name)
        ax[1].plot(x,[t['evaluator_cpu_percent'] for t in ticks],label=name,alpha=.7)
        ax[2].plot(x,[t['rtf'] for t in ticks],label=name,alpha=.7)
    for panel, ylabel in zip(ax,['Evaluator RSS [MiB]','Evaluator CPU [%; 100 = one logical CPU]','Measured simulation / wall time ratio']):
        panel.set(xlabel='Wall time since launch [min]',ylabel=ylabel);panel.grid(alpha=.25);panel.legend()
    fig.savefig(OUT/'resources.png',dpi=140);plt.close(fig)
    (OUT/'resource_comparison.json').write_text(json.dumps(results,indent=2))
    for name,r in results.items(): print(name,json.dumps(r['matched_initial_motion_60_to_100_sim_s']))


if __name__ == '__main__': main()
