#!/usr/bin/env python3
"""Generate a separate full parameter file from measured base_link extents."""
import argparse
import math
from pathlib import Path
import yaml
p=argparse.ArgumentParser()
p.add_argument('--params',required=True);p.add_argument('--output',required=True)
for side in ['front','rear','left','right']: p.add_argument('--'+side,type=float,required=True)
a=p.parse_args()
if not all(math.isfinite(getattr(a,k)) and getattr(a,k)>0 for k in ['front','rear','left','right']): p.error('All measured extents must be finite and positive metres')
out=Path(a.output)
if out.exists(): p.error('Output already exists; choose a new filename')
d=yaml.safe_load(Path(a.params).read_text())
footprint=str([[a.front,a.left],[a.front,-a.right],[-a.rear,-a.right],[-a.rear,a.left]])
for name in ['global_costmap','local_costmap']:
 params=d[name][name]['ros__parameters'];params.pop('robot_radius',None);params['footprint']=footprint
out.write_text(yaml.safe_dump(d,sort_keys=False))
print('Generated only; not applied:',out)
