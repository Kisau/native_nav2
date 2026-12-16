#!/usr/bin/env python3
"""Analyze estimated map-frame AMCL tracking; never ground-truth accuracy."""
import argparse
import csv
import json
import math
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def segment_error(point,path):
    if len(path)<2: return float('nan')
    p=np.asarray(point); a=np.asarray(path[:-1]); b=np.asarray(path[1:]); d=b-a
    u=np.clip(np.sum((p-a)*d,axis=1)/np.maximum(np.sum(d*d,axis=1),1e-12),0,1)
    return float(np.min(np.linalg.norm(p-(a+u[:,None]*d),axis=1)))


def analyze(source):
    rows=list(csv.DictReader(Path(source).open()))
    data={}; errors=[]; route=[]; distance=0.; previous=None; stops=0; stopped=False; tasks={}
    for row in rows:
        t=float(row['receive_time']); event=row['event']; d=json.loads(row['data'])
        data.setdefault(event,[]).append((t,d))
        if event=='global_path' and row['frame']=='map': route=d['points']
        if event=='amcl' and row['frame']=='map':
            errors.append((t,segment_error([d['x'],d['y']],route)))
        if event=='odom':
            if previous: distance+=math.hypot(d['x']-previous['x'],d['y']-previous['y'])
            previous=d
        if event=='diagnostic':
            active=d['stop_reason']!='clear' and (abs(d.get('raw_v') or 0)>1e-6 or abs(d.get('raw_w') or 0)>1e-6)
            if active and not stopped: stops+=1
            stopped=active
        if event=='task_start':
            task=tasks.setdefault(d['goal_id'],{})
            task['start']=t
        if event=='task_result':
            task=tasks.setdefault(d['goal_id'],{})
            task.update(end=t,status=d['status'])
    e=np.array([v for _,v in errors]); e=e[np.isfinite(e)]
    w=np.array([d['w'] for _,d in data.get('nav_cmd',[])])
    signs=np.sign(w[np.abs(w)>.01]); completed=[v for v in tasks.values() if 'end' in v]
    metrics=dict(tracking_mae=float(np.mean(e)) if len(e) else None,tracking_rmse=float(np.sqrt(np.mean(e*e))) if len(e) else None,max_tracking_error=float(np.max(e)) if len(e) else None,tracking_samples=int(len(e)),angular_std=float(np.std(w)) if len(w) else None,angular_sign_switches=int(np.sum(signs[1:]!=signs[:-1])),odom_estimated_distance=distance,safety_stop_episodes=stops,completed_tasks=len(completed),success_rate=sum(v['status']==4 for v in completed)/len(completed) if completed else None,completion_times=[v['end']-v['start'] for v in completed if 'start' in v],incomplete_tasks=len(tasks)-len(completed),trajectory_source='AMCL estimated map pose; not ground truth')
    times=np.array([t for t,_ in data.get('nav_cmd',[])])
    intervals=np.diff(times)
    metrics['command_interval_p95']=float(np.percentile(intervals,95)) if len(intervals) else None
    metrics['command_interval_over_100ms']=int(np.sum(intervals>.1))
    metrics['command_rate_hz']=float(1/np.mean(intervals)) if len(intervals) and np.mean(intervals)>0 else None
    out=Path(source).parent/'analysis';out.mkdir(exist_ok=True)
    (out/'metrics.json').write_text(json.dumps(metrics,indent=2))
    def save(name):
        plt.grid();plt.tight_layout();plt.savefig(out/(name+'.png'));plt.close()
    route_rows=data.get('global_path',[])
    route=route_rows[-1][1]['points'] if route_rows else []
    plt.figure()
    if route: plt.plot(*np.array(route).T,label='Latest global plan')
    xy=[(d['x'],d['y']) for _,d in data.get('amcl',[])]
    if xy: plt.plot(*np.array(xy).T,label='AMCL estimate')
    plt.axis('equal');plt.legend();save('trajectory')
    # Odom is a separate coordinate frame. Plot it separately from map and AMCL.
    odom_xy=[(d['x'],d['y']) for _,d in data.get('odom',[])]
    plt.figure()
    if odom_xy: plt.plot(*np.array(odom_xy).T,label='Odometry estimate')
    plt.axis('equal');plt.xlabel('odom x (m)');plt.ylabel('odom y (m)')
    if odom_xy: plt.legend()
    save('odom_trajectory')
    plt.figure()
    if errors: plt.plot(*np.array(errors).T)
    plt.ylabel('Estimated tracking distance (m)');save('tracking_error')
    for key,name in [('v','linear_velocity'),('w','angular_velocity')]:
        plt.figure()
        for event in ['nav_cmd','relay_cmd','odom']:
            values=data.get(event,[])
            if values: plt.plot([t for t,_ in values],[d[key] for _,d in values],label=event)
        plt.legend();save(name)
    plt.figure()
    for side in ['front','left','right','rear']:
        values=[(t,d[side]) for t,d in data.get('scan_clearance',[]) if side in d and d[side] is not None]
        if values: plt.plot(*np.array(values).T,label=side)
    plt.legend();save('clearance')
    # Compare Nav2 and relay commands against their receive times.
    plt.figure()
    for event in ['nav_cmd','relay_cmd']:
        values=data.get(event,[])
        if values: plt.plot([t for t,_ in values],[d['v'] for _,d in values],label=event)
    plt.legend();save('command_comparison')
    return metrics


def main():
    parser=argparse.ArgumentParser();parser.add_argument('csv',nargs='+');args=parser.parse_args()
    results=[analyze(p) for p in args.csv]
    if len(results)>1:
        out=Path(args.csv[0]).parent/'experiment_comparison.png'
        plt.figure();plt.bar(range(len(results)),[r['tracking_rmse'] or 0 for r in results]);plt.xticks(range(len(results)),[Path(p).parent.name for p in args.csv],rotation=30);plt.ylabel('Estimated tracking RMSE (m)');plt.tight_layout();plt.savefig(out)

if __name__=='__main__': main()
