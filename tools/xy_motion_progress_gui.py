"""Separate read-only Tk viewer of motion_progress.json; no ROS/control API."""
import argparse,json,time,tkinter as tk
from pathlib import Path

COLORS={'leader':'#2563eb','follower':'#ea580c','object':'#059669'}


def phase_label(phase):
    for prefix,label in [('phase2_unloaded','Leader unloaded XY calibration'),
            ('phase3_follower','Follower unloaded base calibration'),
            ('servo_probe','Arm controller response check'),
            ('leader_ungrasped','Leader arm check before grasp')]:
        if phase.startswith(prefix):return label
    return {'startup':'Starting Gazebo and controllers','BASE_APPROACH':'Base approach for grasp',
        'BASE_STOP':'Stopping bases before grasp','pre_grasp':'Preparing grippers','DUAL_GRASP':'Grasping shared object',
        'explicit_monitor_handoff':'Checking grasp monitors','disarmed_graph_audit':'Checking single command writers',
        'home':'Latching arm home','attach':'Checking grasp','SETTLE_AND_BIAS':'Settling and force bias',
        'tare':'Force bias calibration','baseline':'Checking stationary baseline','stationary_before_goal':'Ready; start delay',
        'leader_translation':'Transport: actual measured positions','HOLD':'Goal reached; settling'}.get(phase,phase)


class Viewer:
    def __init__(self,case):
        self.case=Path(case);self.root=tk.Tk();self.root.title('AMIR measured XY transport — '+self.case.parent.name)
        self.root.geometry(f'590x800+{max(0,self.root.winfo_screenwidth()-600)}+64')
        self.root.configure(bg='#f8fafc');self.root.columnconfigure(0,weight=1)
        self.heading=tk.Label(self.root,text='Waiting for measured data',font=('sans',16,'bold'),bg='#f8fafc');self.heading.grid(row=0,column=0,sticky='ew',pady=7)
        self.phase=tk.Label(self.root,text='',font=('sans',11),bg='#f8fafc',wraplength=560);self.phase.grid(row=1,column=0,sticky='ew')
        self.time=tk.Label(self.root,text='',font=('monospace',10),bg='#f8fafc');self.time.grid(row=2,column=0,sticky='ew')
        self.values=tk.Label(self.root,text='',justify='left',font=('monospace',11),bg='#f8fafc');self.values.grid(row=3,column=0,sticky='ew',pady=5)
        self.map=tk.Canvas(self.root,bg='white',height=220,highlightthickness=0);self.map.grid(row=4,column=0,sticky='nsew',padx=7,pady=3)
        self.zoom=tk.Canvas(self.root,bg='white',height=220,highlightthickness=0);self.zoom.grid(row=5,column=0,sticky='nsew',padx=7,pady=3)
        self.root.rowconfigure(4,weight=1);self.root.rowconfigure(5,weight=1)
        self.force=tk.Label(self.root,text='',justify='left',font=('monospace',10),bg='#f8fafc');self.force.grid(row=6,column=0,sticky='ew',pady=4)
        tk.Label(self.root,text='Measured positions only. Closing this window does not stop robots.\nClose Gazebo to stop/exit. Values freeze during paused review.',font=('sans',9),bg='#f8fafc').grid(row=7,column=0,sticky='ew',pady=5)
        self.root.after(250,self.update)

    def plot(self,canvas,data,zoom=False):
        canvas.delete('all');w=max(canvas.winfo_width(),500);h=max(canvas.winfo_height(),160)
        series=data.get('recent' if zoom else 'history',[]);goal=data['goal_world_xy_m'];scale=1000 if zoom else 1
        if zoom and series:
            x=[p[n][0]*scale for p in series for n in COLORS];y=[p[n][1]*scale for p in series for n in COLORS]
        else:x=[0,goal[0]];y=[0,goal[1]]
        dx=max(max(x)-min(x),2. if zoom else .02);dy=max(max(y)-min(y),2. if zoom else .02)
        lo=[min(x)-dx*.1,min(y)-dy*.1];hi=[max(x)+dx*.1,max(y)+dy*.1]
        for i in range(2):
            if hi[i]-lo[i]<1e-12:hi[i]=lo[i]+1.
        def pixel(p):return (60+(p[0]-lo[0])/(hi[0]-lo[0])*(w-85),h-35-(p[1]-lo[1])/(hi[1]-lo[1])*(h-75))
        canvas.create_text(w/2,12,text='Recent 30 simulation seconds — magnified [mm]' if zoom else 'Full requested route and measured path [m]',font=('sans',10,'bold'))
        if zoom and not series:
            canvas.create_text(w/2,h/2,text='Waiting for measured motion',fill='#64748b');return
        for k in range(5):
            x=lo[0]+(hi[0]-lo[0])*k/4;y=lo[1]+(hi[1]-lo[1])*k/4;px,_=pixel([x,lo[1]]);_,py=pixel([lo[0],y])
            canvas.create_line(px,35,px,h-35,fill='#e2e8f0');canvas.create_line(60,py,w-25,py,fill='#e2e8f0')
            canvas.create_text(px,h-21,text=f'{x:.2f}',font=('sans',8));canvas.create_text(33,py,text=f'{y:.2f}',font=('sans',8))
        canvas.create_text(w/2,h-7,text='X');canvas.create_text(15,32,text='Y')
        if not zoom:canvas.create_line(*pixel([0,0]),*pixel(goal),fill='#64748b',dash=(5,5),width=2)
        for index,(name,color) in enumerate(COLORS.items()):
            points=[pixel([p[name][0]*scale,p[name][1]*scale]) for p in series]
            if len(points)>1:canvas.create_line(*[v for p in points for v in p],fill=color,width=2)
            if points:
                px,py=points[-1];canvas.create_oval(px-4,py-4,px+4,py+4,fill=color,outline=color)
            canvas.create_text(105+index*175,27,text=name.title(),fill=color,font=('sans',9,'bold'))

    def update(self):
        try:
            data=json.loads((self.case/'motion_progress.json').read_text());state=data['display_state'];paused=state=='SAFE_STOP_GUI_PAUSED_REVIEW'
            stale=time.monotonic()-data['wall_time']>5. and not paused
            self.heading.configure(text='PAUSED: stopped review' if paused else 'DATA STALE / see terminal' if stale else 'WAITING: clock/measurements' if not data.get('measurement_fresh') else 'MEASURED TRANSPORT' if state=='TRANSPORT' else state,
                                   fg='#b91c1c' if stale or state in ('STOPPED','FAILED') or data.get('evaluation_passed') is False else '#047857')
            qualification='' if 'evaluation_passed' not in data else ' | Evaluation: '+('PASS' if data['evaluation_passed'] else 'FAIL (see terminal)')
            self.phase.configure(text=phase_label(data['phase'])+(' — '+data['stop_reason'] if data.get('stop_reason') else '')+qualification)
            fmt=lambda n: '--' if n is None else f'{n:.1f}'
            eta=data.get('remaining_motion_wall_s');fraction=data.get('measured_object_progress_fraction');elapsed=data.get('motion_elapsed_sim_s')
            speed=data.get('measured_object_xy_speed_m_s')
            percent='--' if fraction is None else f'{fraction*100:.3f}'
            measured_speed='--' if speed is None else f'{speed*1000:.3f}'
            self.time.configure(text=f"Sim {fmt(data['sim_time'])} s | motion {fmt(elapsed)} / {data['nominal_duration_sim_s']:.1f} s\nRTF {fmt(data.get('real_time_factor'))} | remaining ~{fmt(eta/60 if eta is not None else None)} wall min | progress {percent}%\nActual object XY speed: {measured_speed} mm/s")
            lines=['Actual world displacement       X [mm]      Y [mm]']
            for name,p in data['measured_displacement_m'].items():lines.append(f'{name.title():<25} '+(f'{p[0]*1000:9.3f}   {p[1]*1000:9.3f}' if p is not None else '   --          --'))
            self.values.configure(text='\n'.join(lines));self.plot(self.map,data);self.plot(self.zoom,data,True)
            self.force.configure(text='Finger forces [N], left / right; contact flags\n'+'\n'.join(name.title()+': '+ ' / '.join(fmt(v) for v in forces.values())+'   '+str(list(data['contacts'][name].values())) for name,forces in data['force_N'].items()))
        except (OSError,ValueError,KeyError,TypeError):pass
        self.root.after(250,self.update)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--case',required=True,type=Path)
    Viewer(parser.parse_args().case).root.mainloop()
