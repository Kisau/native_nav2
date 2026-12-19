#!/usr/bin/env python3
"""Reproduce the two historical straight windows from immutable saved snapshots."""
import argparse
import json
from pathlib import Path
import yaml
from analyze_straight_line import analyze


def changes(a, b, prefix=''):
    result = []
    for key in sorted(a.keys() | b.keys()):
        if isinstance(a.get(key), dict) and isinstance(b.get(key), dict):
            result.extend(changes(a[key], b[key], prefix+key+'.'))
        elif a.get(key) != b.get(key):
            result.append(dict(parameter=prefix+key, baseline=a.get(key), straight=b.get(key)))
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',required=True)
    args=p.parse_args();out=Path(args.output)
    if out.exists(): p.error('Use a new output directory')
    root=Path(__file__).resolve().parents[1]
    runs=[('baseline','20261216_131856_318504',1797398512.1337867,1797398539.1876578),
          ('straight_candidate','20261216_165604_706439',1797411524.8089886,1797411551.8113563)]
    snapshots=[];metrics={}
    for label,name,start,end in runs:
        run=root/'experiments'/name
        snapshots.append(yaml.safe_load((run/'params_file.yaml').read_text()))
        metrics[label]=analyze(run/'events.csv',start,end,out/label,
            'AMCL map x=15–23m、y=-0.5–1.5m 的連續中段；以首末 AMCL 接收時間封閉窗口，排除任務起步、轉角、到點旋轉與取消')
    comparison=dict(saved_snapshot_changes=changes(*snapshots),
                    historical_bridge_params='not recorded; cannot infer from current YAML',
                    metrics={k:{x:v[x] for x in ('nav_switches','relay_switches','nav_switches_per_m',
                        'odom_estimated_length_m','nav_angular_std','cross_track_rmse_m',
                        'heading_increment_residual_abs_rad')} for k,v in metrics.items()})
    (out/'comparison.json').write_text(json.dumps(comparison,indent=2,ensure_ascii=False))
    print(json.dumps(comparison,indent=2,ensure_ascii=False))

if __name__=='__main__':main()
